"""Two encrypted board clients, independent observations and one physical controller."""

from __future__ import annotations

import json
import queue
import sys
import threading
from concurrent.futures import ThreadPoolExecutor
from time import monotonic
from unittest.mock import Mock

import pytest
from botlab.hil import protocol
from botlab.hil.wsstream import WebSocketStream

from omo import authority, manage, network, wire
from omo.real import monitor
from omo.ros import serve
from omo.wire import omob, robot_sample, ws
from tests.omo.deployment_fixture import controller_pythonpath
from tests.omo.gateway_support import DEVICE, TOKEN, Client, browser_socket, expect_close, open_pipe
from tests.omo.robot_samples import decode_frame
from tests.omo.support import _profile
from tests.omo.test_authority_lifecycle import deploy
from tests.omo.test_board_ownership import ADDRESS
from tests.omo.test_board_ownership import token_file as token_file
from tests.omo.test_live import DRIVE, STREAM
from tests.omo.test_manage import deploy_as_the_page, soon


class Page:
    def __init__(self, raw, keeper, *, legacy=False):
        self.keeper = keeper
        self.client = Client(raw)
        if legacy:
            open_pipe(self.client)
        else:
            stream = WebSocketStream(self.client)
            stream.settimeout(5)
            protocol.send(stream, {"op": "hello", "multi_client": 1})
            assert "omo" in protocol.receive(stream)["device"]["pipes"]
            protocol.send(stream, {"op": "pipe.open", "name": "omo"})
            assert protocol.receive(stream)["pipe"] == "omo"
        self.codec = omob.OmobLink(omob.load())
        self.number = 0
        self.events = []
        self.samples = []

    def _read(self):
        frame = self.client.recv(timeout=5)
        if frame[6] == robot_sample.ROBOT_SAMPLE:
            stream, sample = decode_frame(frame)
            assert stream == STREAM
            self.samples.append(sample)
            return
        arrived = []
        assert not self.codec.receive(frame, arrived)
        [(topic, text, _)] = arrived
        message = json.loads(text)
        if topic == manage.EVENT:
            self.events.append(message)
            return
        assert topic == manage.REPLY and message["id"] == self.number
        return message

    def ask(self, op, **fields):
        self.number += 1
        data = json.dumps(dict(op=op, id=self.number, **fields))
        self.client.send(self.codec.encode(manage.REQUEST, data)[0])
        while (reply := self._read()) is None:
            pass
        return reply

    def deploy(self, files):
        return deploy_as_the_page(self.ask, files)

    def observe(self, selection):
        self.samples.clear()
        reply = self.ask("robot.observe", **selection)
        assert reply["ok"] and reply["motion"] == "ready", reply
        while not self.samples:
            assert self._read() is None
        assert self.samples[0]["joints"]["joint0"]["position"] == 0.1


@pytest.fixture
def board(monkeypatch, tmp_path, token_file):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("PYTHONPATH", controller_pythonpath())
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    monkeypatch.setattr(network, "private_addresses", lambda: (ADDRESS,))
    hardware = Mock(side_effect=AssertionError("unexpected hardware command"))
    terminal = Mock(side_effect=AssertionError("unexpected terminal launch"))
    monkeypatch.setattr(authority, "run_command", hardware)
    monkeypatch.setattr(manage.terminal.TerminalManager, "open", terminal)

    def command(folder, device, options=None):
        assert device == DEVICE
        if options is not None:
            return [sys.executable, "-u", "-c", DRIVE]
        # A single calibrated sample, then wait for the observation's own EOF.
        joints = {name: dict(position=value, velocity=0., effort=0.) for name, value in (("joint0", .1), ("joint1", .3))}
        line = robot_sample.line(dict(joints=joints, calibrated=True, imu={}, _observed=monotonic()))
        return [sys.executable, "-u", "-c", "import sys; print(sys.argv[1]); sys.stdin.buffer.read()", line]

    monkeypatch.setattr(monitor, "command", command)
    ready = queue.Queue()
    bind = ws.serve

    def loopback(handler, host, port, **options):
        assert host in ("127.0.0.1", ADDRESS)
        listener = bind(handler, "127.0.0.1", 0, **options)
        if host == ADDRESS:
            ready.put(listener.socket.getsockname()[1])
        return listener

    monkeypatch.setattr(ws, "serve", loopback)
    buses = wire.WireBus(), wire.WireBus()
    control = manage.DeviceControl()
    keepers = [manage.Keeper(bus, tmp_path, channel=Mock(), device=DEVICE, control=control) for bus in buses]
    server = serve._gateway(DEVICE, 0, tmp_path, buses[0], direct_token_file=token_file, second_wire=buses[1])
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    keepers[0].start()
    keepers[1].start(secondary=True)
    thread.start()
    try:
        url = f"ws://127.0.0.1:{ready.get(timeout=5)}"
        with browser_socket(url) as left, browser_socket(url) as right:
            pages = Page(left, keepers[0], legacy=True), Page(right, keepers[1])
            yield url, pages
    finally:
        server.shutdown()
        thread.join(timeout=5)
        for keeper, bus in zip(keepers, buses):
            keeper.close()
            bus.close()
        assert not thread.is_alive()
        hardware.assert_not_called()
        terminal.assert_not_called()


def test_two_encrypted_pipes_require_opt_in_and_reject_a_third(board):
    url, pages = board
    for page in pages:
        status = page.ask("status")
        assert status["capabilities"]["multi_client"] == 1
        assert not status["capabilities"].get("control_busy")
    with browser_socket(url) as raw:
        protocol.send(WebSocketStream(Client(raw)), {"op": "hello", "multi_client": 1})
        assert expect_close(raw) == (1008, "device busy")
    assert all(page.ask("status")["ok"] for page in pages)
    # Two legacy clients retain their exclusive contract.
    pages[1].client.close()
    soon(lambda: not pages[1].keeper._bus.connected)
    with browser_socket(url) as raw:
        protocol.send(WebSocketStream(Client(raw)), {"op": "hello"})
        assert expect_close(raw) == (1008, "device busy")
    with browser_socket(url) as raw:
        assert Page(raw, pages[1].keeper).ask("status")["ok"]


def test_updated_phone_can_connect_before_a_legacy_desktop(board):
    url, pages = board
    for page in pages:
        page.client.close()
        soon(lambda page=page: not page.keeper._bus.connected)
    with browser_socket(url) as left, browser_socket(url) as right:
        phone = Page(left, pages[0].keeper)
        desktop = Page(right, pages[1].keeper, legacy=True)
        assert phone.ask("status")["capabilities"]["multi_client"] == 1
        assert desktop.ask("status")["ok"]


@pytest.fixture
def observed(board):
    _, pages = board
    profile = _profile().document
    profile["calibration"]["device_id"] = DEVICE
    selection = deploy(pages[0], profile, approve=True)
    selection.pop("seconds")
    # Identical identifiers must never let one peer act on the other's lease.
    selection["stream"] = STREAM
    for page in pages:
        page.observe(selection)
    return pages, dict(mode="real", device=DEVICE, confirm_motion=True, **selection)


def test_unsupported_motion_selection_never_runs_the_default(observed):
    pages, start = observed
    owner = pages[0]
    overrides = [{"parameters": {"motion_id": 1}}, {"motion_id": 0}]
    for fields in overrides:
        reply = owner.ask("start", **start, **fields)
        assert not reply["ok"] and "motion selection" in reply["error"]
        assert owner.keeper._run is None

    reply = owner.ask("start", **start)
    assert reply["ok"], reply
    target = dict(run_id=reply["run"]["id"], stream=STREAM)
    for fields in overrides:
        reply = owner.ask("robot.input", **target, seq=1, tick=monotonic(),
                          reset=False, pressed=["KeyW"], **fields)
        assert not reply["ok"] and "motion selection" in reply["error"]
    # Rejected inputs did not consume a sequence number or change the lease.
    assert owner.ask("robot.input", **target, seq=1, tick=monotonic(), reset=False, pressed=[])["accepted"]
    assert owner.ask("stop", user_stop=True, **target)["ok"]


def busy(reply):
    assert not reply["ok"] and reply["code"] == "control_busy", reply
    assert reply["error"] == "Another client controls this device"


@pytest.mark.parametrize("starter", [0, 1])
def test_only_the_starter_controls_until_stop_or_disconnect(observed, monkeypatch, starter):
    pages, start = observed
    owner, other = pages[starter], pages[1 - starter]
    reply = owner.ask("start", **start)
    assert reply["ok"], reply
    run = owner.keeper._run
    target = dict(run_id=reply["run"]["id"], stream=STREAM)
    status = other.ask("status")
    assert status["capabilities"]["control_busy"] is True and status["run"] is None
    busy(other.ask("log"))
    selection = {key: start[key] for key in ("project_id", "build_id")}
    busy(other.ask("start", **start))
    busy(other.ask("stop"))
    busy(other.ask("stop", user_stop=True, **target))
    busy(other.ask("reset", **selection, **target))
    busy(other.ask("robot.input", **target, seq=1, tick=monotonic(), reset=False, pressed=["KeyW"]))
    busy(other.ask("terminal.open"))
    busy(other.ask("projects.load", **selection))
    busy(other.ask("projects.remove", **selection))

    # The competing page can inspect its model and renew or close only its own monitor.
    assert other.ask("robot.model", stream=STREAM, **selection)["ok"]
    pulse = Mock(wraps=monitor.heartbeat)
    monkeypatch.setattr(monitor, "heartbeat", pulse)
    reply = other.ask("robot.alive", stream=STREAM)
    assert reply["ok"] and reply["multi_client"] == 1 and reply["control_busy"] is True
    pulse.assert_called_once_with(other.keeper._monitor.process)
    assert other.ask("robot.close", stream=STREAM)["ok"]
    assert other.keeper._monitor is None and not run.process.stdin.closed
    assert other.ask("robot.alive", stream=STREAM)["ok"]
    assert pulse.call_count == 1
    reply = owner.ask("robot.alive", stream=STREAM)
    assert reply["ok"] and reply["multi_client"] == 1 and not reply.get("control_busy")
    pulse.assert_called_with(run.process)
    assert owner.ask("robot.input", **target, seq=1, tick=monotonic(), reset=False, pressed=["KeyW"])["accepted"]
    assert owner.ask("status")["run"]["state"] == "running"
    assert not any("command" in sample for sample in other.samples)
    other.observe(dict(stream=STREAM, **selection))

    if starter == 1:
        # Losing the socket cancels the sender, but its restoration still owns the board.
        restoring, release = threading.Event(), threading.Event()
        emit = owner.keeper._stream_event

        def delay(connection, event, **payload):
            if event == "run.restoring":
                restoring.set()
                release.wait(10)
            emit(connection, event, **payload)

        monkeypatch.setattr(owner.keeper, "_stream_event", delay)
        owner.client.close()
        try:
            assert restoring.wait(5) and not run.done.is_set()
            busy(other.ask("start", **start))
        finally:
            release.set()
    else:
        assert owner.ask("stop", user_stop=True, **target)["run"]["released"]
    assert run.done.wait(5) and run.record["released"]
    soon(lambda: not other.ask("status")["capabilities"].get("control_busy"))
    assert not other.ask("robot.alive", stream=STREAM).get("control_busy")
    assert other.ask("status")["run"] is None
    assert not any(event["event"].startswith("run.") for event in other.events)
    assert not any("command" in sample for sample in other.samples)
    result = other.ask("start", **start)
    assert result["ok"] and result["run"]["id"] != target["run_id"], result
    assert other.ask("stop")["run"]["released"]


def test_simultaneous_starts_have_one_winner_who_keeps_control_if_the_other_leaves(observed):
    pages, start = observed
    ready = threading.Barrier(2)

    def compete(page):
        ready.wait(timeout=5)
        return page.ask("start", **start)

    with ThreadPoolExecutor(2) as pool:
        replies = list(pool.map(compete, pages))
    [winner] = [i for i, reply in enumerate(replies) if reply["ok"]]
    busy(replies[1 - winner])
    owner, other = pages[winner], pages[1 - winner]
    assert owner.keeper.running and not other.keeper.running
    other.client.close()
    soon(lambda: other.keeper._monitor is None)
    assert owner.ask("status")["run"]["state"] == "running"
    assert owner.ask("stop")["run"]["released"]


@pytest.mark.parametrize("fail", [False, True])
def test_start_claims_control_before_project_preparation(observed, monkeypatch, fail):
    (first, second), start = observed
    entered, release = threading.Event(), threading.Event()

    def prepare(*args, **kwargs):
        entered.set()
        assert release.wait(10)
        if fail:
            raise manage.Refused("test preparation failed")
        return []

    with monkeypatch.context() as patch, ThreadPoolExecutor(1) as pool:
        patch.setattr(manage, "prepare_project", prepare)
        pending = pool.submit(second.ask, "start", **start)
        try:
            assert entered.wait(5)
            busy(first.ask("start", **start))
            busy(first.ask("stop"))
            assert first.ask("status")["capabilities"]["control_busy"]
            assert not first.keeper.running and not second.keeper.running
        finally:
            release.set()
        reply = pending.result(timeout=5)
    if fail:
        assert not reply["ok"] and reply["error"] == "test preparation failed"
        assert first.ask("start", **start)["ok"]
        assert first.ask("stop")["run"]["released"]
    else:
        assert reply["ok"], reply
        assert second.ask("stop")["run"]["released"]


@pytest.mark.parametrize("fields,value", [({}, 0), ({"motion_id": 2}, 2)])
def test_motion_choices_bound_to_paired_observation(board, fields, value):
    _, (page, _) = board
    profile = _profile().document
    profile["calibration"]["device_id"] = DEVICE
    profile["real_motion"] = {
        "default": 0, "options": [{"value": 0, "label": "short"}, {"value": 2, "label": "long"}],
    }
    selection = deploy(page, profile, approve=True)
    selection.pop("seconds")
    selection["stream"] = STREAM
    reply = page.ask("robot.observe", **selection)
    assert reply["ok"] and reply["real_motion"] == profile["real_motion"]
    while not page.samples:
        assert page._read() is None
    start = dict(mode="real", device=DEVICE, confirm_motion=True, **selection)
    for changes in ({"motion_id": 1}, {"motion_id": False}, {"device": "different"},
                    {"stream": STREAM[::-1] + "x"}, {"build_id": "0" * 64}):
        assert not page.ask("start", **{**start, **changes})["ok"]
        assert page.keeper._run is None
    reply = page.ask("start", **start, **fields)
    assert reply["ok"] and reply["run"]["start_motion"]["value"] == value, reply
    target = dict(run_id=reply["run"]["id"], stream=STREAM)
    assert not page.ask("robot.input", **target, motion_id=0)["ok"]
    assert page.ask("stop", user_stop=True, **target)["ok"]
