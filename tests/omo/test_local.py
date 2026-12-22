"""The controller inherits one private, page-bound link. No listener or ROS."""

import json
import os
import pickle
import socket
import threading
from contextlib import closing, contextmanager
from dataclasses import replace

import pytest

from omo import local, transport
from omo._errors import AdapterError
from omo.bus import COMMAND, INFO, RECEIPT, STATE
from omo.contract import ACTIVE, CONTROL, Receipt
from omo.manage import Refused
from omo.remote import RemoteAdapter
from tests.omo.test_web_sim import BROWSER, FRAME, INITIAL, Page
from tests.omo.test_wire import soon


class Browser(Page):
    revoked = False

    def is_current(self, connection):
        return self.connection == connection and self.connected and not self.revoked


@contextmanager
def controller(sim):
    with sim.attach(sim.page.connection) as fd:
        port = local.HostPort(os.dup(fd), 2)
    with closing(port):
        yield port, RemoteAdapter(port, timeout_s=2)


def test_one_state_decode_and_one_command_encode(monkeypatch):
    page = Browser()
    web = local.LocalSimulation(page, timeout=2)
    commands = []
    page.subscribe(COMMAND, commands.append)
    page.handshake()
    state = replace(INITIAL, sequence=1, stamp=.02, session=FRAME.session, status=ACTIVE)
    receipt = Receipt(True, 1, None, 0, "sim", 1, FRAME.session, CONTROL)
    sample = transport.encode_state(state)
    ack = transport.encode_receipt(receipt)
    payload = transport.encode_frame(FRAME)
    decoded = []
    decode = transport.decode_state

    def observe(text, **opts):
        decoded.append(text)
        return decode(text, **opts)

    def unexpected(*_, **__):
        pytest.fail("the local link must not re-encode the page payload")

    monkeypatch.setattr(transport, "decode_state", observe)
    for field in ("encode_state", "encode_receipt", "encode_info", "encode_frame"):
        monkeypatch.setattr(transport, field, unexpected)
    with controller(web) as (port, adapter):
        assert (adapter.info, adapter.state()) == (BROWSER, INITIAL)
        port.publish(COMMAND, payload)
        soon(lambda: web._pending == FRAME)
        page.publish(RECEIPT, ack)
        page.publish(STATE, sample)
        page.spin(.01)
        assert commands == [payload]
        replies, samples = [], []
        port.subscribe(RECEIPT, replies.append)
        port.subscribe(STATE, samples.append)
        port.spin(1)
        port.spin(1)
        assert replies == [receipt] and samples == [state]
        assert decoded == [sample]


def test_restarting_with_a_large_camera_does_not_requeue_cached_pixels():
    page = Browser()
    web = local.LocalSimulation(page, timeout=2)
    initial = replace(INITIAL, sensors={"camera": (bytes(2**20),)})
    page.publish(INFO, transport.encode_info(BROWSER))
    page.publish(STATE, transport.encode_state(initial))
    page.spin(.01)
    with controller(web) as (port, adapter):
        assert adapter.state() == initial
        heartbeat = json.loads(transport.encode_state(INITIAL))
        heartbeat["sensors"] = {"camera": [None]}
        # Project compilation can outlast many page heartbeats.
        for _ in range(6):
            page.publish(STATE, json.dumps(heartbeat))
            page.spin(.01)
        assert web._host is not None
        # Never suppress a repeated unreadable sample, even at the same stamp.
        heartbeat["inputs"] = []
        samples = []
        port.subscribe(STATE, samples.append)
        page.publish(STATE, json.dumps(heartbeat))
        # The controller must consume a large fault sample while the service sends it.
        writer = threading.Thread(target=page.spin, args=(.01,))
        writer.start()
        port.spin(2)
        writer.join(2)
        assert not writer.is_alive() and not samples[0].inputs[-1].valid


def test_invalid_control_is_refused_before_reaching_the_page():
    page = Browser()
    web = local.LocalSimulation(page, timeout=2)
    page.handshake()
    with controller(web) as (_, adapter):
        denied = adapter.command(replace(FRAME, output={"ctrl": [1, 2]}))
        assert not denied.accepted and "ctrl" in denied.reason
        assert web.idle_marker() == (1, 0)


@pytest.mark.parametrize("end", ["new_page", "revoked", "foreign_message"])
def test_old_project_cannot_reach_the_next_connection_or_send_management(end):
    page = Browser()
    web = local.LocalSimulation(page, timeout=2)
    page.handshake()
    with controller(web) as (port, _):
        if end == "new_page":
            page.connection += 1
            page.handshake()
        elif end == "revoked":
            page.revoked = True
            port.publish(COMMAND, transport.encode_frame(FRAME))
        else:
            local._send(port._socket, b'{"op":"start"}')
        with pytest.raises(AdapterError, match="disconnected"):
            port.spin(2)
        assert web._command_count == 0
    page.revoked = False
    with controller(web) as (_, adapter):
        assert adapter.generation == (2 if end == "new_page" else 1)


def test_stale_launch_and_failed_spawn_leave_no_controller_channel():
    page = Browser()
    web = local.LocalSimulation(page, timeout=2)
    page.handshake()
    with pytest.raises(Refused), web.attach(0):
        pytest.fail("accepted a stale page")
    with pytest.raises(OSError), web.attach(1):
        raise OSError("spawn failed")
    assert web._host is None
    with controller(web) as (_, adapter):
        assert adapter.state() == INITIAL


def test_oversized_controller_prefix_never_reads_the_body():
    parent, child = socket.socketpair()
    with parent, child:
        child.sendall(local._LENGTH.pack(local.MAX_FRAME_BYTES + 1))
        parent.settimeout(.5)
        with pytest.raises(ValueError, match="size"):
            local._Inbox(parent).receive()


def test_host_only_accepts_contract_classes_from_its_private_channel():
    parent, child = socket.socketpair()
    with parent, closing(local.HostPort(child.detach(), 1)) as port:
        assert local._Inbox(parent).receive() == b"H"
        local._send(parent, pickle.dumps(Browser()))
        with pytest.raises(AdapterError, match="invalid sample"):
            port.spin(1)


@pytest.mark.parametrize("progress", [0, 1, 5])
def test_busy_snapshot_link_completes_only_the_unwritten_tail(monkeypatch, progress):
    parent, child = socket.socketpair()
    with parent, child:
        parent.settimeout(1)
        child.settimeout(1)
        send = os.write

        def short_write(fd, packet):
            assert fd == parent.fileno()
            if not progress:
                raise BlockingIOError
            return send(fd, packet[:progress])

        with monkeypatch.context() as patch:
            patch.setattr(local.os, "write", short_write)
            local._send(parent, b"the first packet", snapshot=True)
        local._send(parent, b"next")
        inbox = local._Inbox(child)
        assert inbox.receive(1) == b"the first packet"
        assert inbox.receive(1) == b"next"


def test_commands_keep_the_socket_timeout_path(monkeypatch):
    parent, child = socket.socketpair()
    with parent, child:
        parent.settimeout(1)
        child.settimeout(1)
        with monkeypatch.context() as patch:
            patch.setattr(local.os, "write", lambda *_: pytest.fail("unexpected state write"))
            local._send(parent, b"C{}")
        assert local._Inbox(child).receive(1) == b"C{}"


def test_local_snapshot_preserves_all_fields_and_never_reuses_measurements():
    state = replace(INITIAL, sequence=13, stamp=.26, session="s", status=ACTIVE,
                    sim_data={"ctrl": (3.0,)}, parameters={"speed": 4.0},
                    sensors={"cam": (b"\x00" * 8,)}, controls=(), paused=True)
    parsed = transport.decode_state(transport.encode_state(state))
    packet = local._pack(parsed)
    assert len(packet) < len(pickle.dumps(parsed, protocol=5))
    parsed.parameters["speed"] = 7.0
    assert local._unpack(packet) == state
    assert local._unpack(local._pack(parsed)) == parsed
    for inputs in ([], [{"name": "simulation", "valid": False}],
                   [{"name": "simulation", "valid": 1}],
                   [{"name": "simulation", "valid": True}] * 2):
        other = transport.decode_state(json.dumps({**json.loads(transport.encode_state(state)), "inputs": inputs}))
        assert other.inputs != state.inputs
        assert local._unpack(local._pack(other)) == other


def test_wrong_local_snapshot_width_disconnects_the_reader():
    parent, child = socket.socketpair()
    with parent, closing(local.HostPort(child.detach(), 1)) as port:
        assert local._Inbox(parent).receive() == b"H"
        local._send(parent, pickle.dumps((1, 2)))
        with pytest.raises(AdapterError, match="invalid sample"):
            port.spin(1)


def test_coalesced_samples_are_delivered_one_per_spin_without_another_write():
    parent, child = socket.socketpair()
    with parent, child:
        inbox = local._Inbox(parent)
        assert inbox.receive(0) is None
        parent.settimeout(.3)
        child.sendall(b"".join(local._LENGTH.pack(len(item)) + item for item in (b"H", b"C{}", b"R{}")))
        assert [inbox.receive(0) for _ in range(3)] == [b"H", b"C{}", b"R{}"]
        assert inbox.receive(0) is None


@pytest.mark.parametrize("partial", [b"\x00", local._LENGTH.pack(3) + b"ab"])
def test_partial_frame_does_not_lose_its_progress_timeout(partial):
    parent, child = socket.socketpair()
    with parent, child:
        parent.settimeout(.05)
        inbox = local._Inbox(parent)
        child.sendall(local._LENGTH.pack(1) + b"H" + partial)
        assert inbox.receive() == b"H"
        with pytest.raises(socket.timeout):
            inbox.receive()


@pytest.mark.parametrize("capacities, expected", [
    ([440, 440, 1024, 1000], [{3, 4}, {3, 4, 5, 6}]),
    ([1024, 1024, 1024, 1024], []),
    ([1024, 0, 440, 1024], []),
    ([440, 1024, 1024, 1024], []),
    ([440, 440, 1024, None], []),
])
def test_cpu_preference_respects_allowed_set_and_restores_on_exit(monkeypatch, capacities, expected):
    from omo import affinity

    changes = []

    def capacity(path):
        value = capacities[int(path.parent.name[3:]) - 3]
        if value is None:
            raise OSError("topology unavailable")
        return str(value)

    with monkeypatch.context() as patch:
        patch.setattr(affinity.sys, "platform", "linux")
        patch.setattr(affinity.os, "sched_getaffinity", lambda pid: {3, 4, 5, 6}, raising=False)
        patch.setattr(affinity.os, "sched_setaffinity", lambda pid, cpus: changes.append(cpus), raising=False)
        patch.setattr(affinity.Path, "read_text", capacity)
        with pytest.raises(RuntimeError), affinity.hil_cpus():
            raise RuntimeError
    assert changes == expected
