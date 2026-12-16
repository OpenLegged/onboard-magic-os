"""Host and adapter in two halves with a byte stream between them: the bus
that needs no ROS 2, and the chain of ``omo sim`` over it — in lockstep and
in real time."""
from __future__ import annotations

import contextlib
import json
import socket
import threading
import time
from unittest.mock import Mock

import numpy as np
import pytest
from botlab.hil.protocol import MAX_FRAME_BYTES

from omo import transport
from omo._errors import OmoError
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, INFO, RECEIPT, RESET, STATE
from omo.contract import ACTIVE
from omo.host import FAULT, STANDBY, ControlHost
from omo.remote import RemoteAdapter
from omo.ros.bus import RosBus
from omo.sim.node import FRAME, PERIOD, SimNode
from omo.wire import MAX_FRAME, WireBus, decode, encode
from omo.wire import bus as wire
from omo.wire.relay import Relay
from tests.omo.conftest import FAR, native, write_arm_project
from tests.omo.test_ros import Graph, stand_in

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


# -- the bus -------------------------------------------------------------------


def pair():
    """Two buses over one socket pair — and the sockets themselves."""
    left, right = socket.socketpair()
    near, far = WireBus(), WireBus()
    near.attach(left)
    far.attach(right)
    return near, far, (left, right)


def spin_until(bus: WireBus, done, seconds: float = 5.0) -> None:
    """Spin ``bus`` until ``done`` holds: what was sent takes a moment to cross."""
    limit = bus.now + seconds
    while not done():
        assert bus.now < limit, "nothing arrived"
        bus.spin(0.05)


def soon(done, seconds: float = 5.0) -> None:
    """Wait for what another thread does."""
    limit = time.monotonic() + seconds
    while not done():
        assert time.monotonic() < limit, "it never happened"
        time.sleep(0.005)


def test_a_message_crosses_as_it_was_written_and_a_kept_one_reaches_a_late_subscriber():
    near, far, _ = pair()
    here, frames = [], []
    near.subscribe(COMMAND, here.append)
    far.subscribe(COMMAND, frames.append)
    near.publish(COMMAND, "frame 1")
    assert (here, frames) == ([], [])  # nothing is delivered where it is published
    spin_until(far, lambda: frames)
    near.spin(0.05)
    assert (frames, here) == (["frame 1"], ["frame 1"])  # the far end and this one's own subscribers

    first, late = [], []
    far.subscribe(INFO, first.append)
    near.publish(INFO, "what the adapter is", keep=True)
    spin_until(far, lambda: first)
    far.subscribe(INFO, late.append, keep=True)
    assert (first, late) == (["what the adapter is"], ["what the adapter is"])
    near.close()
    far.close()


def test_a_peer_that_connects_late_is_told_what_the_adapter_is_and_where_it_is():
    host = WireBus()
    host.listen("127.0.0.1", 0)
    adapter = WireBus()
    told = (
        (INFO, "what it is", True), (STATE, "where it is", False),
        (COMMAND, "frame 3", False), (RECEIPT, "receipt", False),
    )
    for topic, text, keep in told:
        adapter.publish(topic, text, keep=keep)  # nobody is listening yet

    adapter.dial("127.0.0.1", host.port)
    got = []
    for topic in (INFO, STATE, COMMAND, RECEIPT):
        host.subscribe(topic, lambda text, t=topic: got.append((t, text)))

    spin_until(host, lambda: len(got) == 2)
    host.spin(0.05)  # nothing follows
    assert got == [(INFO, "what it is"), (STATE, "where it is")]  # a command is not repeated to a new peer
    host.close()
    adapter.close()


def test_a_listener_tells_each_new_peer_where_it_is_and_takes_the_next_after_one_is_gone():
    adapter = WireBus()
    adapter.listen("127.0.0.1", 0)
    spinning = threading.Thread(target=adapter.spin_forever, daemon=True)
    spinning.start()
    try:
        adapter.publish(INFO, "what it is", keep=True)
        adapter.publish(STATE, "where it was")
        for count, expected in enumerate(("where it was", "where it is now")):
            if count:
                adapter.publish(STATE, expected)
            host = WireBus()
            host.dial("127.0.0.1", adapter.port)
            got = []
            for topic in (INFO, STATE, COMMAND, RECEIPT):
                host.subscribe(topic, lambda text, t=topic, got=got: got.append((t, text)))
            spin_until(host, lambda got=got: len(got) == 2)
            assert got == [(INFO, "what it is"), (STATE, expected)]
            host.close()
            soon(lambda: not adapter.connected)
        assert adapter.gone is None  # a listener is never done with peers
    finally:
        adapter.close()
        spinning.join(5)


def test_a_peer_that_is_gone_is_waited_out_and_no_timer_runs():
    near, far, _ = pair()
    fired = []
    near.every(0.01, lambda: fired.append(1))
    far.close()

    started = near.now
    near.spin(0.05)  # finds the peer gone, and still takes its time
    assert near.now - started >= 0.049
    assert near.gone == "the peer is gone: the peer closed the connection"
    started = near.now
    near.spin(0.05)
    assert near.now - started >= 0.049
    assert fired == []
    near.close()


@pytest.mark.parametrize(
    "announced",
    [
        b"\x00\x00\x00\x05hello",
        b"\xff\xff\xff\xff",
        b'\x00\x00\x00\x08{"topic":1}',
        b"\x00\x00\x00\x02\xff\xfe",
    ],
)
def test_what_is_not_a_message_ends_the_link(announced):
    near, far, (_, right) = pair()
    right.sendall(announced)  # under the bus on the other end
    near.spin(0.05)
    assert near.gone.startswith("the peer is gone: ")
    near.close()
    far.close()


def test_a_timer_runs_once_per_spin_on_the_clock_of_this_bus():
    near, _, _ = pair()
    fired = []
    near.every(0.03, lambda: fired.append(near.now))
    started = near.now

    near.spin(0.2)
    assert len(fired) == 1
    assert 0.029 <= fired[0] - started <= 0.2
    near.spin(0.2)
    assert len(fired) == 2
    assert 0.059 <= fired[1] - started <= 0.45  # the second one kept the first one's phase
    near.close()


def test_a_closed_bus_is_an_error_to_spin_and_its_spin_forever_ends():
    near, _, _ = pair()
    near.close()
    with pytest.raises(OmoError, match="this bus is closed"):
        near.spin(0.1)
    near.spin_forever()  # returns at once
    with pytest.raises(OmoError, match="this bus is closed"):
        near.listen("127.0.0.1", 0)
    near.publish(STATE, "nobody hears this, and nothing is raised")


@pytest.mark.parametrize("who", ["peer", "own"])
def test_spin_forever_ends_when_the_peer_is_gone_or_the_bus_is_closed(who):
    near, far, _ = pair()
    spinning = threading.Thread(target=near.spin_forever, daemon=True)
    spinning.start()
    time.sleep(0.02)
    (far if who == "peer" else near).close()
    spinning.join(5)
    assert not spinning.is_alive()


def test_a_message_is_four_bytes_of_length_then_json():
    frame = encode("state", 'a "state"', keep=True)
    assert frame[:4] == len(frame[4:]).to_bytes(4, "big")
    assert json.loads(frame[4:]) == {"topic": "state", "text": 'a "state"', "keep": True}

    buffer = bytearray(frame + frame)
    assert decode(buffer) == ("state", 'a "state"', True)
    assert decode(buffer) == ("state", 'a "state"', True)
    assert buffer == bytearray()
    assert decode(bytearray(frame[:5])) is None  # not whole yet


def test_frame_limit_counts_the_prefix_and_rejects_an_oversize_header_immediately():
    assert MAX_FRAME + 4 == MAX_FRAME_BYTES == 48 * 1024 * 1024
    assert decode(bytearray(MAX_FRAME.to_bytes(4, "big"))) is None
    with pytest.raises(wire.FrameTooLarge, match=str(MAX_FRAME_BYTES + 1)):
        decode(bytearray((MAX_FRAME + 1).to_bytes(4, "big")))
    text = "x" * (1024 * 1024 + 1)
    assert decode(bytearray(encode(STATE, text))) == (STATE, text, False)


def test_encoded_envelope_limit_is_checked_before_caching_or_delivery(monkeypatch):
    # Shrink the budget to test exact fits, including non-ASCII JSON escapes.
    text = '相机 "1"'
    frame = encode(STATE, text, keep=True)
    monkeypatch.setattr(wire, "MAX_FRAME", len(frame) - 4)
    bus = WireBus()
    bus.publish(STATE, text, keep=True)
    with pytest.raises(wire.FrameTooLarge):
        bus.publish(STATE, text + "x", keep=True)
    peer = Mock()
    bus.attach(peer)
    with pytest.raises(wire.FrameTooLarge, match=str(len(frame) + 1)):
        bus.publish(STATE, text + "x", keep=True)
    peer.sendall.assert_called_once_with(frame)
    kept = []
    bus.subscribe(STATE, kept.append, keep=True)
    assert kept == [text]
    bus.close()


def test_a_bus_takes_one_listener_and_one_peer():
    bus = WireBus()
    bus.listen("127.0.0.1", 0)
    with pytest.raises(OmoError, match="already listens, or has, or had, a peer"):
        bus.listen("127.0.0.1", 0)
    with pytest.raises(OmoError, match="already listens, or has, or had, a peer"):
        bus.attach(socket.socketpair()[0])
    assert bus.port > 0
    bus.close()


# -- the chain over it ---------------------------------------------------------


class OnTheWire:
    """The simulated robot at the other end of a real stream, spun in a
    thread of its own — as it is in another process. ``commands`` is the
    sequence of every control frame that arrived, ``states`` of every state
    published; call ``record`` once the host is built, and from then on
    ``periods`` holds, for each control period that ran, the sequence of the
    command it ran under and the physics after it."""

    def __init__(self, project, *, pace=FRAME, **options):
        self.bus = WireBus()
        self.project = CompiledProject(write_arm_project(project, **options))
        self.commands = []
        self.states = 0
        self.history = []  # (generation, period, the command the period ran under, the physics after it)
        self.failure = None
        self._last = (-1, -1)  # (generation, period) of the last state written down
        self._from = (-1, -1)  # and of the one ``record`` drew the line after
        # before the node's own, so that a period is recorded under the frame that ran it
        self.bus.subscribe(COMMAND, self._on_command)
        self.node = SimNode(self.bus, self.project, pace=pace)
        self.bus.subscribe(STATE, self._on_state)
        self._thread = threading.Thread(target=self._spin, daemon=True)

    @property
    def adapter(self):
        return self.node.adapter

    @property
    def periods(self) -> list:
        """What was written down since ``record``."""
        return [entry for entry in self.history if entry[:2] > self._from]

    @property
    def under(self) -> list[int]:
        """The sequence of the command each recorded period ran under."""
        return [sequence for _, _, sequence, _ in self.periods]

    @property
    def physics(self) -> np.ndarray:
        return np.array([row for *_, row in self.periods])

    def record(self) -> None:
        """Count the periods from here on. The state the host's opening reset
        left may still be on its way to this subscriber; it is not one of
        them."""
        state = self.adapter.state()
        self._from = (state.generation, state.sequence)

    def serve(self, address=("127.0.0.1", 0)) -> None:
        """Wait for a host on ``address``; port 0 leaves the choice open."""
        self.bus.listen(*address)
        self._thread.start()

    def attach(self, stream) -> None:
        self.bus.attach(stream)
        self._thread.start()

    def _spin(self) -> None:
        try:
            self.bus.spin_forever()
        except Exception as error:
            self.failure = error

    def _on_command(self, text: str) -> None:
        self.commands.append(transport.decode_frame(text).sequence)

    def _on_state(self, text: str) -> None:
        self.states += 1
        state = transport.decode_state(text)
        moment = (state.generation, state.sequence)
        if moment <= self._last:
            return  # the same state again: the timer telling a late host the robot is there
        self._last = moment
        data = self.adapter.data
        self.history.append(
            (*moment, self.commands[-1] if self.commands else 0,
             np.concatenate([data.qpos, data.qvel, data.ctrl]))
        )

    def close(self) -> None:
        self.bus.close()
        self._thread.join(5)
        self.project.close()
        if self.failure is not None:
            raise self.failure


def hosted(bus, project, *, timeout_s=1.0, validity_s=None, **options) -> ControlHost:
    return ControlHost(
        write_arm_project(project, **options),
        adapter=RemoteAdapter(bus, timeout_s=timeout_s),
        validity_s=validity_s,
    )


@contextlib.contextmanager
def joined(bus, sim: OnTheWire, tmp_path, **adapter_options):
    try:
        with hosted(bus, tmp_path / "host", **adapter_options) as host:
            yield sim, host
    finally:
        bus.close()
        sim.close()


@contextlib.contextmanager
def over_a_pair(tmp_path, *, timeout_s=1.0, validity_s=None, **options):
    """The host and the simulated robot on the same project, in lockstep,
    each on its own end of a socket pair."""
    left, right = socket.socketpair()
    sim = OnTheWire(tmp_path / "sim", **options)
    sim.attach(right)
    bus = WireBus()
    bus.attach(left)
    with joined(bus, sim, tmp_path, timeout_s=timeout_s, validity_s=validity_s, **options) as halves:
        yield halves


@contextlib.contextmanager
def over_tcp(tmp_path, *, pace, timeout_s=1.0, **options):
    """The simulated robot on the same project, waiting on a port of its
    own; the host reaches it over TCP."""
    sim = OnTheWire(tmp_path / "sim", pace=pace, **options)
    sim.serve()
    bus = WireBus()
    bus.dial("127.0.0.1", sim.bus.port)
    with joined(bus, sim, tmp_path, timeout_s=timeout_s, **options) as halves:
        yield halves


@pytest.mark.parametrize(("order", "mapping"), [((0, 1), None), ((1, 0), [1, 0])])
def test_over_a_wire_in_lockstep_the_chain_is_the_native_one(tmp_path, order, mapping):
    options = dict(order=order, mapping=mapping, target=FAR)
    reference = native(write_arm_project(tmp_path / "native", **options))
    with over_a_pair(tmp_path, **options) as (sim, host):
        sim.record()
        summary = host.run(0.8)
        assert sim.under == list(range(1, 41))  # each period ran under its own command
        states = sim.states
        time.sleep(0.07)  # the timer went on; no frame did

    assert sim.states > states  # the robot kept saying where it is
    assert len(sim.periods) == 40  # and still did not move: nothing runs between two frames
    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, 40, 40, 0)
    assert summary.seconds == pytest.approx(0.8)
    assert np.array_equal(sim.physics, reference)


def test_over_a_wire_in_real_time_the_chain_is_the_native_one_if_every_command_makes_its_period(tmp_path):
    options = dict(target=FAR)
    reference = native(write_arm_project(tmp_path / "native", **options), 20)
    with over_tcp(tmp_path, pace=PERIOD, **options) as (sim, host):
        sim.record()
        summary = host.run(0.4)

    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, 20, 20, 0)
    if sim.under[:20] != list(range(1, 21)):
        pytest.skip(
            "a command reached the adapter after its period ran: a timing this machine did not keep"
        )
    assert np.array_equal(sim.physics[:20], reference)


def test_a_host_that_comes_after_the_robot_waited_starts_where_the_generation_started(tmp_path):
    options = dict(target=FAR)
    reference = native(write_arm_project(tmp_path / "native", **options))
    sim = OnTheWire(tmp_path / "sim", **options)
    sim.serve()
    try:
        time.sleep(0.07)  # some periods of the robot's own, nobody computing
        assert sim.states >= 2 and sim.adapter.time == 0.0  # it went on saying where it is, and did not move
        bus = WireBus()
        bus.dial("127.0.0.1", sim.bus.port)
        with joined(bus, sim, tmp_path, **options) as (_, host):
            sim.record()
            summary = host.run(0.2)
    finally:
        sim.close()

    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, 10, 10, 0)
    assert np.array_equal(sim.physics, reference[:10])


def test_an_adapter_that_goes_away_over_a_wire_ends_the_run(tmp_path):
    with over_a_pair(tmp_path, timeout_s=0.2) as (sim, host):
        host.start()
        host.tick()
        assert sim.adapter.status == ACTIVE

        sim.bus.close()  # the robot's process is gone
        report = host.tick()
        assert host.state == FAULT
        assert host.reason == "command 2 was refused: no receipt from the adapter within 0.2 s"
        assert (report.receipt.accepted, report.period) == (False, None)


def test_a_command_that_cannot_live_a_control_period_is_a_fault_over_a_wire(tmp_path):
    with over_a_pair(tmp_path, validity_s=0.01) as (sim, host):
        host.start()
        host.tick()
        assert host.state == FAULT
        # the state after the period was the verdict; the host's stop frame followed
        assert host.reason == "the adapter stopped: command 1 expired at 0.01 s"
        assert (sim.adapter.status, sim.adapter.reason) == ("stopped", "stop command 1")


# -- through a relay -----------------------------------------------------------


@contextlib.contextmanager
def over_a_relay(tmp_path, **options):
    """Host, relay and simulated robot: two streams where there was one."""
    sim = OnTheWire(tmp_path / "sim", **options)
    sim.serve()
    local, remote = WireBus(), WireBus()
    remote.dial("127.0.0.1", sim.bus.port)
    local.listen("127.0.0.1", 0)
    relay = Relay(local, remote)
    relaying = threading.Thread(target=relay.spin_forever, daemon=True)
    relaying.start()
    bus = WireBus()
    bus.dial("127.0.0.1", local.port)
    try:
        with joined(bus, sim, tmp_path, **options) as (sim, host):
            yield sim, host
    finally:
        relaying.join(5)


def test_through_a_relay_the_chain_is_still_the_native_one(tmp_path):
    options = dict(target=FAR)
    reference = native(write_arm_project(tmp_path / "native", **options))
    with over_a_relay(tmp_path, **options) as (sim, host):
        sim.record()
        summary = host.run(0.4)
        # the host was told what it drives
        assert (host.adapter.target_id, host.adapter.joints) == ("sim", ("joint0", "joint1"))

    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, 20, 20, 0)
    assert np.array_equal(sim.physics, reference[:20])


def test_a_relay_ends_when_its_adapter_is_gone(tmp_path):
    sim = OnTheWire(tmp_path / "sim")
    sim.serve()
    local, remote = WireBus(), WireBus()
    remote.dial("127.0.0.1", sim.bus.port)
    local.listen("127.0.0.1", 0)
    told = []
    local.subscribe(INFO, told.append)
    relaying = threading.Thread(target=Relay(local, remote).spin_forever, daemon=True)
    relaying.start()
    soon(lambda: told)  # the relay reached the robot, and passed on what it is

    sim.bus.close()  # the robot's process is gone
    relaying.join(5)
    assert not relaying.is_alive()
    assert (local.gone, remote.gone) == (None, "the peer is gone: the peer closed the connection")
    sim.close()


# -- through a relay onto ROS 2 ------------------------------------------------


@contextlib.contextmanager
def onto_ros(tmp_path, monkeypatch, **options):
    """The chain as it runs on a board: the host and the relay as two ROS 2
    nodes, under the stand-in for ``rclpy``; the simulated robot behind a
    byte stream that the relay dialed. Yields the robot, the host and the
    relay's thread, which ends by itself once the robot is gone."""
    node = stand_in(monkeypatch)
    sim = OnTheWire(tmp_path / "sim", **options)
    sim.serve()
    host_node, relay_node = node(), node()
    Graph(host_node, relay_node)
    wire = WireBus()
    wire.dial("127.0.0.1", sim.bus.port)
    relaying = threading.Thread(
        target=Relay(RosBus(relay_node, publish=(INFO, STATE, RECEIPT)), wire).spin_forever,
        daemon=True,
    )
    relaying.start()
    try:
        bus = RosBus(host_node, publish=(COMMAND, RESET))
        with joined(bus, sim, tmp_path, **options) as halves:
            yield *halves, relaying
    finally:
        relaying.join(5)


def test_through_a_relay_onto_ros_2_the_chain_is_still_the_native_one(tmp_path, monkeypatch):
    options = dict(target=FAR)
    reference = native(write_arm_project(tmp_path / "native", **options))
    with onto_ros(tmp_path, monkeypatch, **options) as (sim, host, relaying):
        sim.record()
        summary = host.run(0.4)

    assert not relaying.is_alive()  # the robot went, and the relay ended with it
    assert sim.under == list(range(1, 21))
    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, 20, 20, 0)
    assert np.array_equal(sim.physics, reference[:20])


def test_an_interrupt_closes_both_sides_and_joins_their_threads(monkeypatch):
    """When ``Relay.spin_forever`` is interrupted (Ctrl-C while waiting), both
    buses are closed and their spin threads have left before the interrupt
    reaches the caller's teardown — otherwise destroying an rclpy node races
    with its executor thread and aborts the process (a real board, 2026-12-12)."""

    class Side:
        def __init__(self):
            self.closed = threading.Event()
            self.spinning = threading.Event()
            self.left = False

        def subscribe(self, topic, callback, *, keep=False):
            pass

        def publish(self, topic, text, *, keep=False):
            pass

        def close(self):
            self.closed.set()

        def spin_forever(self):
            self.spinning.set()
            self.closed.wait(5)
            time.sleep(0.05)  # still unwinding after close() — must be joined before return
            self.left = True

    local, remote = Side(), Side()

    class InterruptedEvent(threading.Event):
        def wait(self, timeout=None):
            local.spinning.wait(5)
            remote.spinning.wait(5)
            raise KeyboardInterrupt

    # Replace the relay module's reference to ``threading`` only, leaving the
    # stdlib ``threading.Event`` that ``Thread.start()`` uses untouched.
    fake_threading = type("T", (), {"Thread": threading.Thread, "Event": InterruptedEvent})
    monkeypatch.setattr("omo.wire.relay.threading", fake_threading)

    with pytest.raises(KeyboardInterrupt):
        Relay(local, remote).spin_forever()

    assert local.closed.is_set() and remote.closed.is_set()
    assert local.left and remote.left
