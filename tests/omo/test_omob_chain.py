"""The chain over BotLab's wire: a page that speaks OMOB v1, the service's bus
that reads it, and the control host behind — a camera policy, in lockstep,
every command answered and every period computed on the state the page
showed for it.
"""

from __future__ import annotations

import contextlib
import json
import queue
import socket
import threading
from contextlib import closing
from dataclasses import replace

import numpy as np
import pytest

from omo import transport, wire
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, DETACH, INFO, MANAGE_REPLY, MANAGE_REQUEST, RECEIPT, RESET, STATE
from omo.contract import ACTIVE, STOP, Receipt
from omo.host import STANDBY, ControlHost
from omo.remote import RemoteAdapter
from omo.ros import serve
from omo.sim import SimAdapter
from omo.web_sim import WebSimulation
from omo.wire import WireBus, omob
from tests.omo.conftest import browser_info, browser_state, write_arm_project
from tests.omo.gateway_support import DEVICE, TOKEN, browser_socket, session_socket
from tests.omo.test_board_gateway import open_pipe, status
from tests.omo.test_hil_subscription import CONTROLLER
from tests.omo.test_omob_wire import decoded, floats, jpeg
from tests.omo.test_web_sim import BROWSER, INITIAL

if omob.load() is None:  # a broken pin or install, never a reason to skip (see test_omob_wire.py)
    pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}", pytrace=False)

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")
pytest.importorskip("PIL.Image")

PERIOD = 0.02
STEPS = 10


def shown(step: int) -> dict:
    """A page's sensors at a step, as BotLab's wire carries them: the camera's
    image moves, its depth frame ages, the floor is scanned again."""
    depth = np.asarray([(step * 8192) % 65536, 65535], dtype="<u2")
    return {
        "rgbd": (
            {"kind": "jpeg", "width": 2, "height": 1, "channel": 1,
             "data": jpeg([[step * 20, 0, 255 - step * 20], [0, step * 10, 0]], 2, 1)},
            {"kind": "depth16", "width": 2, "height": 1, "channel": 2, "data": depth},
        ),
        "depth": (
            {"kind": "depth16", "width": 2, "height": 1, "channel": 2, "data": depth[::-1],
             "age_steps": step % 3},
        ),
        "obs-height-scan": (floats(-1, -0.25 * step),),
    }


def read(step: int) -> dict:
    """The same sensors as the controller reads them: a JPEG decoded and its pixels normalized, a
    16-bit depth normalized, a float slot as it is."""
    def image(values):
        return (np.asarray(values, dtype="<u2").astype("<f4") / np.float32(65535)).tobytes()

    depth = [(step * 8192) % 65536, 65535]
    return {
        "rgbd": (decoded(shown(step)["rgbd"][0]["data"]), image(depth)),
        "depth": (image(depth[::-1]), floats(step % 3)),
        "obs-height-scan": (floats(-1, -0.25 * step),),
    }


class Page:
    """BotLab's page as OMO plays it, on the wire BotLab's page speaks: it
    describes itself, shows where the robot is with its sensors, answers each
    command with a receipt and one period, and follows each reset."""

    def __init__(self, info, initial):
        self.bus = WireBus(page_wire=True)
        self.info, self.initial, self.state = info, initial, initial
        self.frames = []  # the controls it took, with the telemetry each announced
        self.stops = []
        self.resets = []
        self.nodes = {}  # kind of sensor -> its node id, as the reset subscribed it
        self.bus.subscribe(RESET, self.reset)
        self.bus.subscribe(COMMAND, self.command)

    def describe(self, sensors=None):
        """What the host sees when the pipe opens: the description, then where the robot is."""
        self.bus.publish(INFO, transport.encode_info(self.info), keep=True)
        self.show(sensors)

    def show(self, sensors=None):
        self.bus.publish(STATE, replace(self.state, sensors=sensors))

    def reset(self, text):
        generation, project = transport.decode_web_reset(text)
        self.resets.append((generation, project))
        self.nodes = {node["data"].get("outputMode", node["type"]): node["id"] for node in project["sensors"]}
        self.state = replace(self.initial, generation=generation + 1)
        # A reset is a device that restarted: it describes itself again, then shows where it is.
        self.describe({self.nodes[kind]: slots for kind, slots in shown(0).items()})

    def command(self, text):
        frame, telemetry = transport.decode_web_command(text)
        self.bus.publish(RECEIPT, Receipt(
            True, frame.sequence, None, self.state.stamp, frame.target_id, frame.generation,
            frame.session, frame.kind,
        ))
        if frame.kind == STOP:
            self.stops.append(frame)
            return
        self.frames.append((frame, telemetry))
        self.state = replace(self.state, sequence=self.state.sequence + 1,
                             stamp=self.state.stamp + PERIOD, session=frame.session, status=ACTIVE)
        self.show({self.nodes[kind]: slots for kind, slots in shown(self.state.sequence).items()})


@contextlib.contextmanager
def chain(tmp_path):
    """The page on its bus, the service's bus behind it, and a control host
    on the far side of the service — as `omo serve` and a host process stand."""
    folder = write_arm_project(tmp_path / "arm", controller=CONTROLLER)
    with closing(CompiledProject(folder)) as model:
        sim = SimAdapter(model.physics.model, model.physics.data)
        page = Page(browser_info(sim.model), replace(browser_state(sim.snapshot()), stamp=3.125))
        left, right = socket.socketpair()
        page.bus.attach(left)
        service = WireBus()
        service.attach(right)
        page.describe()
        # The service's own wire to the host: the JSON envelope, as between `omo serve` and a host.
        near, far = socket.socketpair()
        adapter, inside = WireBus(), WireBus()
        adapter.attach(near)
        inside.attach(far)
        WebSimulation(adapter, service, timeout=5.0)
        spinning = [threading.Thread(target=bus.spin_forever, daemon=True) for bus in (page.bus, service, adapter)]
        for thread in spinning:
            thread.start()
        try:
            with ControlHost(folder, adapter=RemoteAdapter(inside, timeout_s=2.0)) as host:
                yield page, service, host
        finally:
            for bus in (page.bus, service, adapter):
                bus.close()
            for thread in spinning:
                thread.join(5)


def test_a_camera_policy_runs_in_lockstep_over_the_page_wire(tmp_path, monkeypatch):
    with chain(tmp_path) as (page, service, host):
        computed = []
        compute = host.project.compute

        def record(state, **kwargs):
            computed.append((state.sequence, state.sensors))
            return compute(state, **kwargs)

        monkeypatch.setattr(host.project, "compute", record)
        summary = host.run(PERIOD * STEPS)

    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, STEPS, STEPS, 0)
    assert summary.stop_confirmed
    assert isinstance(service._link, omob.OmobLink)
    # One reset opened the run, with the controller's subscription; every period was computed on the
    # state the page showed for it, its sensors included; each command expired one period later.
    [(generation, project)] = page.resets
    assert generation == 1 and sorted(node["type"] for node in project["sensors"]) == [
        "obs-camera", "obs-camera", "obs-height-scan"]
    assert [sequence for sequence, _ in computed] == list(range(STEPS))
    nodes = {node["data"].get("outputMode", node["type"]): node["id"] for node in project["sensors"]}
    assert set(nodes) == {"rgbd", "depth", "obs-height-scan"}
    for sequence, sensors in computed:
        assert sensors == {nodes[kind]: slots for kind, slots in read(sequence).items()}
    assert [frame.sequence for frame, _ in page.frames] == list(range(1, STEPS + 1))
    assert [frame.expires_at for frame, _ in page.frames] == pytest.approx(
        [page.initial.stamp + PERIOD * index for index in range(2, STEPS + 2)])
    told = [telemetry for _, telemetry in page.frames]
    every = round(1 / PERIOD / 10)
    assert all(telemetry is not None for telemetry in told[::every])
    assert all(telemetry is None or telemetry["compute_ms"] > PERIOD * 1000
               for index, telemetry in enumerate(told) if index % every)
    first, *rest = [telemetry["receipt_ms"] for telemetry in told if telemetry is not None]
    assert first is None and all(isinstance(ms, float) for ms in rest)
    [stop] = page.stops
    assert (stop.sequence, stop.kind) == (STEPS, STOP)


def test_the_installed_board_serves_a_page_on_botlab_wire_behind_its_gateway(tmp_path, monkeypatch):
    """`omo serve --device`: the page's WebSocket, the HIL v2 handshake and the controller pipe as
    before, then OMOB on the pipe, the device's management included."""
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    started = queue.Queue()
    create = serve._gateway

    def capture(*args, **options):
        server = create(*args, **options)
        started.put(server)
        return server

    monkeypatch.setattr(serve, "_gateway", capture)
    threading.Thread(
        target=serve.run, args=(("127.0.0.1", 0), tmp_path), kwargs={"local": True, "device": DEVICE},
        daemon=True,
    ).start()
    url = f"ws://127.0.0.1:{started.get(timeout=5).socket.getsockname()[1]}"
    page, device = omob.OmobLink(omob.load()), omob.OmobLink(omob.load())

    def ask(ws, number):
        """The page's management asks, as BotLab's does: one request, one reply that names it."""
        ws.send(page.encode(MANAGE_REQUEST, json.dumps({"id": number, "op": "status"}))[0])
        arrived, buffer = [], bytearray()
        while not arrived:
            buffer += ws.recv(timeout=5)
            device.receive(buffer, arrived)
        [(topic, reply, _)] = arrived
        assert topic == MANAGE_REPLY
        reply = json.loads(reply)
        assert (reply["ok"], reply["id"]) == (True, number)
        return reply["simulation"]

    def show(ws):
        ws.send(b"".join(page.encode(INFO, transport.encode_info(BROWSER), keep=True)
                         + page.encode(STATE, INITIAL)))

    with session_socket(url), browser_socket(url) as ws:
        open_pipe(ws)
        assert not ask(ws, 1)["ready"]
        show(ws)
        assert ask(ws, 2)["ready"]
        ws.send(page.encode(DETACH, "{}")[0])  # the page unloaded its model
        assert not ask(ws, 3)["ready"]
        show(ws)
        assert ask(ws, 4)["ready"]
    with session_socket(url), browser_socket(url) as ws:
        # The next page may be OMO's own, on the JSON envelope.
        open_pipe(ws)
        assert not status(ws, 5)["ready"]
        ws.send(wire.encode(INFO, transport.encode_info(BROWSER))
                + wire.encode(STATE, transport.encode_state(INITIAL)))
        assert status(ws, 6)["ready"]
