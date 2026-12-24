"""Realtime HIL over the direct page link: draining, hand-over and the real socket."""

from __future__ import annotations

import contextlib
import json
import os
import socket
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

import pytest

from omo import local, transport
from omo.bus import COMMAND, INFO, MANAGE_REPLY, RECEIPT, STATE
from omo.contract import (
    ACTIVE,
    CONTROL,
    STOP,
    CommandFrame,
    Receipt,
)
from omo.host import ControlHost
from omo.remote import RemoteAdapter
from omo.wire import WireBus, omob
from omo.wire.page import PageLink
from tests.omo.conftest import ARM_CONTROLLER, browser_info, browser_state, write_arm_project
from tests.omo.test_local import Paired
from tests.omo.test_web_sim import BROWSER, INITIAL

if omob.load() is None:
    pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}", pytrace=False)

REALTIME_BROWSER = replace(
    BROWSER, wire="omob/1", protocol_minor=1,
    clock_modes=("lockstep", "realtime"), default_clock_mode="realtime",
)


def clock_subscription(state_hz=200, timeout=0.1):
    return {
        "plans": [], "fields": [],
        "clock": {"mode": "realtime", "state_rate_hz": state_hz, "command_timeout_s": timeout},
    }


def active_state(sequence, stamp, *, generation=2, session="s", **change):
    return replace(INITIAL, generation=generation, sequence=sequence, stamp=stamp,
                   status=ACTIVE, session=session, **change)


def control_frame(sim, sequence, *, session="s", generation=None, kind=CONTROL, expires_at=None):
    state = sim.state
    now = sim._trusted_stamp if sim._trusted_stamp is not None else state.stamp
    return CommandFrame(
        "sim", state.generation if generation is None else generation,
        session, "omo", "run", sequence,
        now + 1.0 if expires_at is None else expires_at,
        kind, "botlab" if kind == CONTROL else "", (),
        {"ctrl": [0.0]} if kind == CONTROL else None,
    )


def send_command(sim, sequence, **change):
    frame = control_frame(sim, sequence, **change)
    sim._command(transport.encode_frame(frame))
    return frame


class RawLink:
    """A page stream over a plain socket pair, read as OMOB once the peer speaks it."""

    def __init__(self, sock):
        self.sock = sock
        self.connection = SimpleNamespace(socket=sock, closed=False)
        self.records = None
        self._timeout = None

    @property
    def pending(self):
        return False

    def settimeout(self, timeout):
        self._timeout = timeout

    def recv(self, size):
        return self.sock.recv(size)

    def sendall(self, data):
        self.sock.sendall(data)

    def close(self):
        self.sock.close()


class Channel:
    """The service's end of the controller channel as the controller's port sees it."""

    def __init__(self):
        self.service, self.socket = socket.socketpair()
        self.socket.settimeout(2)
        self.inbox = local._Inbox(self.socket)
        self.said = []

    def send(self, packet):
        self.said.append(packet)

    def receive(self, wait=0.0):
        return self.inbox.receive(wait)


def spin_until(bus, done, seconds=2.0):
    deadline = time.monotonic() + seconds
    while not done():
        assert time.monotonic() < deadline, "the controller never reached the expected state"
        bus.spin(0.01)


def send_page(peer, encoder, topic, message, *, keep=False):
    data = b"".join(encoder.encode(topic, message, keep=keep))
    if hasattr(peer, "sendall"):
        peer.sendall(data)
    else:
        peer.send(data)


def drain_socket(sock):
    sock.setblocking(False)
    try:
        while True:
            try:
                if not sock.recv(65536):
                    return
            except BlockingIOError:
                return
    finally:
        sock.setblocking(True)


def realtime_controller(*, state_hz=200, timeout=0.5):
    """A controller endpoint in realtime on one end of a raw OMOB socket."""
    left, right = socket.socketpair()
    link = RawLink(left)
    page = WireBus()
    page.attach(link)
    port = Channel()
    bus = local.DirectBus(page, link, port, None)
    sim = local.DirectSimulation(bus, page, port, timeout=timeout)
    bus.simulation = sim
    encoder = omob.OmobLink(omob.load())
    send_page(right, encoder, INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
    send_page(right, encoder, STATE, INITIAL)
    spin_until(bus, lambda: sim.state == INITIAL)
    sim._reset(transport.encode_reset(INITIAL.generation, project=clock_subscription(state_hz, timeout)))
    drain_socket(right)  # the reset frame the page side would have read
    send_page(right, encoder, INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
    spin_until(bus, lambda: sim._clock is not None)
    send_page(right, encoder, STATE, replace(INITIAL, generation=2))
    spin_until(bus, lambda: sim.state is not None and sim.state.generation == 2)
    drain_socket(right)
    return SimpleNamespace(port=port, bus=bus, sim=sim, link=link, peer=right, encoder=encoder)


def close_controller(ctl):
    for sock in (ctl.peer, ctl.link.sock, ctl.port.service, ctl.port.socket):
        with contextlib.suppress(OSError):
            sock.close()


def test_slow_controller_drains_a_socket_backlog_to_the_latest_state_and_counts_skips(monkeypatch):
    ctl = realtime_controller(state_hz=200)
    try:
        sim, bus, encoder = ctl.sim, ctl.bus, ctl.encoder
        delivered = []
        bus.subscribe(STATE, delivered.append)
        original = omob.PendingState.decode
        decoded = []

        def counted(self):
            decoded.append(self.sequence)
            return original(self)

        monkeypatch.setattr(omob.PendingState, "decode", counted)
        send_command(sim, 1)
        # Four samples would be one control period's worth on a 50 Hz control grid.
        send_page(ctl.peer, encoder, STATE, active_state(1, 1 / 200))
        for sequence in range(2, 5):
            send_page(ctl.peer, encoder, STATE, active_state(sequence, sequence / 200))
        spin_until(bus, lambda: sim.state.sequence == 4)
        assert sim.state.stamp == pytest.approx(0.02)
        assert decoded == [4]
        assert sim.skipped_states == 0

        # The controller is busy: the page piles up more states on the socket.
        for sequence in range(5, 13):
            send_page(ctl.peer, encoder, STATE, active_state(sequence, sequence / 200))
        spin_until(bus, lambda: sim._meta is not None and sim._meta.sequence == 12
                   and isinstance(sim._latest, omob.PendingState))
        assert sim.state.sequence == 4
        assert decoded == [4]  # intermediates were only read at the fixed header
        # Finishing the computation and sending the next command delivers only the newest sample.
        send_command(sim, 2)
        assert (sim.state.sequence, sim.state.stamp) == (12, pytest.approx(0.06))
        assert sim.skipped_states == 1
        assert decoded == [4, 12]
        bus.spin(0.001)
        # The endpoint announces the initial state to the first subscriber too.
        assert [state.sequence for state in delivered] == [0, 4, 12]
    finally:
        close_controller(ctl)


def test_realtime_spin_returns_while_the_page_keeps_sending():
    ctl = realtime_controller(state_hz=50)
    try:
        sim, bus, encoder = ctl.sim, ctl.bus, ctl.encoder
        send_command(sim, 1)
        send_page(ctl.peer, encoder, STATE, active_state(1, 0.02))
        spin_until(bus, lambda: sim.state.sequence == 1)
        payload = b"".join(encoder.encode(STATE, active_state(1, 0.02)))
        stop = threading.Event()

        def flood():
            ctl.peer.settimeout(0.05)
            try:
                while not stop.is_set():
                    try:
                        ctl.peer.sendall(payload)
                    except socket.timeout:
                        continue
            except OSError:
                pass

        writer = threading.Thread(target=flood, daemon=True)
        writer.start()
        try:
            for _ in range(5):
                started = time.monotonic()
                bus.spin(0.02)
                assert time.monotonic() - started < 0.5
            # Management still gets through while the page keeps the socket readable.
            ctl.port.said.clear()
            local._send(ctl.port.service, b"Q")
            spin_until(bus, lambda: any(packet.startswith(b"q") for packet in ctl.port.said))
            assert json.loads(ctl.port.said[-1][1:])["ready"]
        finally:
            stop.set()
            with contextlib.suppress(OSError):
                ctl.peer.shutdown(socket.SHUT_RDWR)
            writer.join(2)
            assert not writer.is_alive()
    finally:
        close_controller(ctl)


def test_drain_bound_keeps_management_packets_and_receipts_moving(monkeypatch):
    ctl = realtime_controller(state_hz=50)
    try:
        sim, bus, encoder, port = ctl.sim, ctl.bus, ctl.encoder, ctl.port
        send_command(sim, 1)
        send_page(ctl.peer, encoder, STATE, active_state(1, 0.02))
        spin_until(bus, lambda: sim.state.sequence == 1)
        drain_socket(ctl.peer)
        receipts = []
        bus.subscribe(RECEIPT, receipts.append)
        monkeypatch.setattr(local, "_DRAIN_FRAMES", 4)
        receipt = Receipt(True, 1, None, 0.02, "sim", 2, "s", CONTROL)
        reply = b"".join(encoder.encode(MANAGE_REPLY, '{"id":7,"ok":true}'))
        heartbeat = b"".join(encoder.encode(STATE, active_state(1, 0.02)))
        batch = b"".join(encoder.encode(RECEIPT, receipt)) + heartbeat * 10
        local._send(port.service, b"Q")
        local._send(port.service, b"R" + reply)
        local._send(port.service, b"X")
        ctl.peer.sendall(batch)
        bus.spin(0.05)
        # Service packets are served before the capped drain of page frames, and the receipt
        # among the first frames reaches the host too.
        assert receipts == [receipt]
        status = next(packet for packet in port.said if packet.startswith(b"q"))
        assert json.loads(status[1:])["ready"]
        ctl.peer.setblocking(False)
        try:
            forwarded = bytearray()
            while True:
                try:
                    chunk = ctl.peer.recv(65536)
                except BlockingIOError:
                    break
                if not chunk:
                    break
                forwarded += chunk
        finally:
            ctl.peer.setblocking(True)
        assert reply in forwarded
        assert bus.reset_requested is not None
        bus.reset_requested()
        assert b"A" in port.said
    finally:
        close_controller(ctl)


@contextlib.contextmanager
def attached_controller(service):
    """The controller process's side of a real hand-over, played in this process.
    It gets descriptors of its own, as a child process would, so closing the
    controller's side never closes the service's."""
    with service.attach(service._link) as (page_fd, channel_fd):
        page_fd, channel_fd = os.dup(page_fd), os.dup(channel_fd)
        port = local.DirectPort(channel_fd, 2)
        link = None
        try:
            record = port.take()
            link = PageLink.attached(page_fd, record)
            page = WireBus()
            page.attach(link)
            page.connection = record["link"]
            page.seed_codec(record["omob"])
            port.send(b"T")
            bus = local.DirectBus(page, link, port, None)
            sim = local.DirectSimulation(bus, page, port, timeout=record["timeout"])
            bus.simulation = sim
            sim.restore(record["sim"])
            sim.announce()
            yield SimpleNamespace(
                record=record, port=port, link=link, page=page, bus=bus, sim=sim,
            )
        finally:
            port.close()
            if link is not None:
                link.connection.socket.close()
            else:
                os.close(page_fd)


def read_page(paired, reader):
    arrived = []
    deadline = time.monotonic() + 5
    while not arrived:
        assert time.monotonic() < deadline, "nothing arrived on the page link"
        wait = max(0.001, deadline - time.monotonic())
        reader.receive(bytearray(paired.page.recv(timeout=wait)), arrived)
    return arrived


def wait_relay_back(service, seconds=5):
    deadline = time.monotonic() + seconds
    while service.stream.relay is not None:
        assert time.monotonic() < deadline, "the page link did not come back to the service"
        time.sleep(0.01)


def test_realtime_hand_over_returns_a_live_endpoint_and_can_start_again():
    paired = Paired(records=True)
    try:
        encoder = omob.OmobLink(omob.load())
        reader = omob.OmobLink(omob.load())
        send_page(paired.page, encoder, INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
        send_page(paired.page, encoder, STATE, INITIAL)
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation

        with attached_controller(service) as ctl:
            sim, bus = ctl.sim, ctl.bus
            sim._reset(transport.encode_reset(sim.state.generation, project=clock_subscription(50, 0.1)))
            [(topic, text, _)] = read_page(paired, reader)
            assert topic == "reset"
            generation, project = transport.decode_web_reset(text)
            assert generation == 1
            assert project["clock"] == {
                "mode": "realtime", "state_rate_hz": 50, "command_timeout_s": 0.1,
            }
            send_page(paired.page, encoder, INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
            spin_until(bus, lambda: sim._clock is not None)
            send_page(paired.page, encoder, STATE, replace(INITIAL, generation=2))
            spin_until(bus, lambda: sim.state is not None and sim.state.generation == 2)

            send_command(sim, 1)
            send_page(paired.page, encoder, STATE, active_state(1, 0.02, last_applied_command_seq=1))
            spin_until(bus, lambda: sim.state.sequence == 1)
            # Slow compute: states pile up while busy, then the next command delivers the latest.
            send_page(paired.page, encoder, STATE, active_state(2, 0.04, last_applied_command_seq=1))
            send_page(paired.page, encoder, STATE, active_state(3, 0.06, last_applied_command_seq=1))
            spin_until(bus, lambda: sim._meta is not None and sim._meta.sequence == 3)
            send_command(sim, 2)
            assert (sim.state.sequence, sim.skipped_states) == (3, 1)
            # One more lazy state is still waiting when the run ends.
            send_page(paired.page, encoder, STATE, active_state(4, 0.08, last_applied_command_seq=1))
            spin_until(bus, lambda: isinstance(sim._latest, omob.PendingState)
                       and sim._meta.sequence == 4)
            local._hand_back(ctl.port, ctl.page, sim, ctl.link)
            wait_relay_back(service)
        service.disconnect()
        assert service._clock is not None and service._clock["mode"] == "realtime"
        assert service._origin == 0.0
        assert service._meta.sequence == 4
        assert service.skipped_states == 1
        assert not isinstance(service._latest, omob.PendingState)
        # The service now reads realtime states itself, advancing one state period and keeping
        # the newest snapshot; a pause is delivered even though the controller had been busy.
        assert service._reason is None
        send_page(paired.page, encoder, STATE,
                  active_state(5, 0.10, paused=True, last_applied_command_seq=1))
        paired.wait(lambda: service.state is not None and service.state.sequence == 5)
        assert service.state.paused and service.status()["ready"]
        assert service._clock is not None

        # A second run starts right away from the handed-back realtime endpoint.
        with attached_controller(service) as ctl:
            record = ctl.record
            assert record["sim"]["clock"]["mode"] == "realtime"
            assert record["sim"]["origin"] == 0.0
            assert record["sim"]["skipped"] == 2  # grids 2 and 4 were never delivered
            assert record["sim"]["meta"]["sequence"] == 5
            assert ctl.sim._clock is not None and ctl.sim.state.sequence == 5
            assert ctl.page._link is not None and ctl.page._link._realtime
            ctl.sim._reset(transport.encode_reset(
                ctl.sim.state.generation, project=clock_subscription(50, 0.1)))
            read_page(paired, reader)
            send_page(paired.page, encoder, INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
            spin_until(ctl.bus, lambda: ctl.sim._clock is not None)
            send_page(paired.page, encoder, STATE, replace(INITIAL, generation=3))
            spin_until(ctl.bus, lambda: ctl.sim.state is not None and ctl.sim.state.generation == 3)
            assert ctl.sim.status()["ready"]
            local._hand_back(ctl.port, ctl.page, ctl.sim, ctl.link)
            wait_relay_back(service)
        service.disconnect()
        assert service._clock is not None and service.state.generation == 3
    finally:
        paired.close()


def test_a_realtime_controller_killed_after_taking_the_page_closes_the_page_link():
    paired = Paired(records=True)
    try:
        encoder = omob.OmobLink(omob.load())
        reader = omob.OmobLink(omob.load())
        send_page(paired.page, encoder, INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
        send_page(paired.page, encoder, STATE, INITIAL)
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation
        with attached_controller(service) as ctl:
            sim, bus = ctl.sim, ctl.bus
            sim._reset(transport.encode_reset(sim.state.generation, project=clock_subscription(50, 0.1)))
            read_page(paired, reader)
            send_page(paired.page, encoder, INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
            spin_until(bus, lambda: sim._clock is not None)
            send_page(paired.page, encoder, STATE, replace(INITIAL, generation=2))
            spin_until(bus, lambda: sim.state is not None and sim.state.generation == 2)
            send_command(sim, 1)
            send_page(paired.page, encoder, STATE, active_state(1, 0.02))
            spin_until(bus, lambda: sim.state.sequence == 1)
            # No hand-back: the controller's channel just ends, as a killed process's does.
            ctl.port.socket.shutdown(socket.SHUT_RDWR)
            paired.wait(lambda: not paired.wire.connected, seconds=3)
            assert paired.ended.wait(2)
        service.disconnect()
    finally:
        paired.close()


@contextlib.contextmanager
def realtime_page_thread(paired, encoder, info, initial, duration):
    """The page on the encrypted socket: resets, 500 Hz states and receipts."""
    reader = omob.OmobLink(omob.load())
    stop = threading.Event()
    errors = []
    seen = SimpleNamespace(resets=[], commands=[], states=0)
    state = replace(initial, generation=1, sequence=0, stamp=0.0)

    def send(topic, message, *, keep=False):
        send_page(paired.page, encoder, topic, message, keep=keep)

    def run():
        nonlocal state
        next_state = None
        try:
            while not stop.is_set():
                arrived = []
                try:
                    data = paired.page.recv(timeout=0.0005)
                except TimeoutError:
                    data = None
                except OSError:
                    break
                if data is not None:
                    reader.receive(bytearray(data), arrived)
                for topic, payload, _ in arrived:
                    if topic == "reset":
                        generation, project = transport.decode_web_reset(payload)
                        seen.resets.append(project)
                        state = replace(initial, generation=generation + 1, sequence=0, stamp=0.0)
                        send(INFO, transport.encode_info(info), keep=True)
                        send(STATE, state)
                        next_state = time.monotonic() + 1 / 500
                    elif topic == COMMAND:
                        frame, _telemetry = transport.decode_web_command(payload)
                        seen.commands.append(frame)
                        send(RECEIPT, Receipt(
                            True, frame.sequence, None, state.stamp, frame.target_id,
                            frame.generation, frame.session, frame.kind,
                        ))
                        if frame.kind == STOP:
                            stop.set()
                now = time.monotonic()
                if next_state is not None and now >= next_state and not stop.is_set():
                    seq = state.sequence + 1
                    state = replace(
                        state, sequence=seq, stamp=seq / 500, session="s", status=ACTIVE,
                    )
                    send(STATE, state)
                    seen.states += 1
                    next_state = max(next_state + 1 / 500, now)
        except Exception as error:  # surface a page-side failure from the test thread
            errors.append(error)

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    try:
        yield seen, stop, errors, thread
    finally:
        stop.set()
        thread.join(5)
        assert not thread.is_alive()


def test_realtime_500_hz_over_the_encrypted_direct_socket(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    folder = write_arm_project(
        tmp_path / "arm",
        controller=ARM_CONTROLLER.replace("control_hz=50, physics_hz=200",
                                          "control_hz=500, physics_hz=500"),
    )
    from contextlib import closing

    from omo.botlab_project import CompiledProject
    from omo.sim import SimAdapter

    with closing(CompiledProject(folder)) as project:
        sample = SimAdapter(project.physics.model, project.physics.data).snapshot()
        info = replace(
            browser_info(project.physics.model),
            control_period=1 / 500, timestep=0.002,
            wire="omob/1", protocol_minor=1,
            clock_modes=("lockstep", "realtime"), default_clock_mode="realtime",
        )
        initial = browser_state(sample)
    initial = replace(initial, generation=1, sequence=0, stamp=0.0)

    paired = Paired(records=True)
    try:
        encoder = omob.OmobLink(omob.load())
        send_page(paired.page, encoder, INFO, transport.encode_info(info), keep=True)
        send_page(paired.page, encoder, STATE, initial)
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation
        with realtime_page_thread(paired, encoder, info, initial, 0.1) as (seen, stop, errors, _):
            with attached_controller(service) as ctl:
                try:
                    adapter = RemoteAdapter(ctl.bus, timeout_s=2.0)
                    with ControlHost(folder, adapter=adapter) as host:
                        assert adapter.realtime
                        assert adapter.info.control_period == pytest.approx(0.002)
                        summary = host.run(0.04)
                    assert not errors, errors
                    assert summary.realtime
                    assert summary.steps > 0 and summary.accepted > 0
                    assert summary.stop_confirmed
                    assert seen.resets and seen.resets[0]["clock"] == {
                        "mode": "realtime", "state_rate_hz": 500, "command_timeout_s": 0.01,
                    }
                    assert any(frame.kind == CONTROL for frame in seen.commands)
                    assert any(frame.kind == STOP for frame in seen.commands)
                    assert seen.states > 0
                finally:
                    local._hand_back(ctl.port, ctl.page, ctl.sim, ctl.link)
                    wait_relay_back(service)
        service.disconnect()
    finally:
        paired.close()
