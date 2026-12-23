"""The page link of the paired service, and the controller process that takes it for a run.

The service reads the page itself between runs; a run hands the socket to the
controller process with the record keys and counts and the endpoint's state,
and reads the controller's relay of the page's management meanwhile; the run's
end hands it all back. Here the controller is played by the test over the same
channel a real one inherits, on descriptors of its own as a process has them,
with the records decrypted either way to prove the counts run on across the
hand-over without a gap or a repeat.
"""

import json
import os
import pickle
import socket
import threading
import time
from concurrent.futures import Future
from dataclasses import astuple, replace

import pytest
from botlab.hil.wsstream import WebSocketStream

from omo import board_channel, local, transport
from omo.bus import COMMAND, INFO, MANAGE_REQUEST, RECEIPT, STATE
from omo.contract import ACTIVE, CONTROL, Receipt
from omo.hil.timing import Step
from omo.manage import REPLY, Refused
from omo.remote import RemoteAdapter
from omo.wire import ws
from omo.wire.bus import WireBus, decode, encode
from omo.wire.page import MAX_RECORD, PageLink
from tests.omo.gateway_support import CONNECT_OPTIONS, DEVICE
from tests.omo.test_board_channel import BOARD_TOKEN, Client
from tests.omo.test_web_sim import BROWSER, FRAME, INITIAL, Page

pytest.importorskip("websockets")
from websockets.sync.client import connect as ws_connect  # noqa: E402

ORIGIN = "https://botlab.example"


class Browser(Page):
    """A page with a lease, as the ROS tests read one."""

    revoked = False

    def is_current(self, connection):
        return self.connection == connection and self.connected and not self.revoked


class Lease:
    """The gateway's stream as the page link sees it: a lease to check, a socket
    to close. Under it the records of the direct route, or the connection alone."""

    def __init__(self, inner):
        self.websocket = inner
        self.grant = None
        self.revoked = False

    @property
    def connection(self):
        inner = self.websocket
        return inner.socket if isinstance(inner, local.Records) else inner

    def check_lease(self):
        if self.revoked:
            raise OSError("gateway session ended")
        if self.connection.closed and not self.connection.detached:
            raise OSError("the page disconnected")

    def close(self):
        self.websocket.close()


class Paired:
    """The service's side of one page link — a WireBus with the endpoint on
    it, reading a PageStream — and the page connected to it.

    The page speaks the JSON envelope over a plain socket, or the direct
    route's encrypted records (``records=True``: the page is a ``Client``
    that pairs as the browser does)."""

    def __init__(self, *, records=False):
        self.records = records
        self.server = ws.serve(self._serve, "127.0.0.1", 0, max_size=MAX_RECORD)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        url = f"ws://127.0.0.1:{self.server.socket.getsockname()[1]}/device/board"
        self.wire = WireBus()
        self.simulation = None
        self.seen = {topic: [] for topic in (STATE, RECEIPT, REPLY, MANAGE_REQUEST)}
        for topic, sink in self.seen.items():
            self.wire.subscribe(topic, sink.append)
        self.ended = threading.Event()
        if records:
            self.page = Client(ws_connect(url, origin=ORIGIN, open_timeout=5, compression=None, **CONNECT_OPTIONS),
                               token=BOARD_TOKEN, origin=ORIGIN)
        else:
            self.page = WebSocketStream(ws_connect(url, origin=ORIGIN, open_timeout=5, compression=None, **CONNECT_OPTIONS))
            self.page.settimeout(5)

    def _serve(self, connection):
        try:
            if self.records:
                pair = board_channel._Records(connection, BOARD_TOKEN, DEVICE, ORIGIN, connection.recv(5))
                stream = local.PageStream(Lease(pair))
                stream.settimeout(5)
                # The pairing's first record, as the gateway's stream serves it.
                stream._left = memoryview(pair.recv(5))
            else:
                stream = local.PageStream(Lease(connection))
            self.lease = stream._stream
            self.simulation = local.LocalSimulation(self.wire, timeout=2)
            self.wire.serve_peer(stream)
        finally:
            self.ended.set()

    def send(self, topic, text):
        """The page says something on its link: a record either way."""
        frame = encode(topic, text)
        if self.records:
            self.page.send(frame)
        else:
            self.page.sendall(frame)

    def read(self):
        """The page's next record, as the wire decodes it: ``(topic, text)``."""
        if self.records:
            frame = self.page.recv()
        else:
            frame = self.page.websocket.recv(timeout=5)
        return decode(bytearray(frame))[:2]

    def wait(self, done, seconds=5):
        deadline = time.monotonic() + seconds
        while not done():
            assert time.monotonic() < deadline, "nothing arrived"
            time.sleep(0.01)

    def close(self):
        try:
            self.page.close()
        except OSError:
            pass
        self.server.shutdown()
        self.wire.close()


def test_the_page_link_hands_over_to_a_controller_and_comes_back():
    paired = Paired()
    try:
        paired.send(INFO, transport.encode_info(BROWSER))
        paired.send(STATE, transport.encode_state(INITIAL))
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation
        assert service.idle_marker() == (1, 0)
        with service.attach(service._link) as (page_fd, channel_fd):
            assert service.stream.relay is not None
            # The controller, over the channel it inherits.
            port = local.DirectPort(os.dup(channel_fd), 2)
            record = port.take()
            assert (record["keys"], record["link"], record["sim"]["info"]) == (None, 1, BROWSER)
            link = PageLink.attached(os.dup(page_fd), record)
            port.send(b"T")
            assert service._relay.taken.wait(1)
            # The page's next word reaches the controller alone, not the service.
            state = replace(INITIAL, sequence=1, stamp=.02, session=FRAME.session, status=ACTIVE)
            paired.send(STATE, transport.encode_state(state))
            assert decode(bytearray(link.recv(1 << 16)))[:2] == (STATE, transport.encode_state(state))
            assert paired.seen[STATE] == [transport.encode_state(INITIAL)]
            # The service answers the page through the controller.
            paired.wire.publish(REPLY, json.dumps({"id": 7, "ok": True}))
            packet = port.receive(2)
            assert packet[:1] == b"R"
            link.sendall(packet[1:])
            assert paired.read() == (REPLY, '{"id": 7, "ok": true}')
            # The controller's management frames reach the service as the page's own.
            port.send(b"M" + paired.wire.frames(MANAGE_REQUEST, '{"id":8,"op":"status"}')[0])
            paired.wait(lambda: paired.seen[MANAGE_REQUEST])
            assert paired.seen[MANAGE_REQUEST] == ['{"id":8,"op":"status"}']
            back = link.detach()
            back.pop("socket")
            port.send(b"B" + local._pack({**back, "sim": record["sim"], "omob": record["omob"]}))
            # (The page's socket is the service's own here: nothing to release.)
        service.disconnect()
        assert service.stream.relay is None and service._host is None
        # The page is the service's again.
        after = replace(state, sequence=2, stamp=.04)
        paired.send(STATE, transport.encode_state(after))
        paired.wait(lambda: len(paired.seen[STATE]) == 2)
    finally:
        paired.close()


def test_a_controller_that_never_took_the_page_leaves_it_with_the_service():
    paired = Paired()
    try:
        paired.send(INFO, transport.encode_info(BROWSER))
        paired.send(STATE, transport.encode_state(INITIAL))
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation
        with service.attach(service._link) as (_, channel_fd):
            port = local.DirectPort(os.dup(channel_fd), 2)
            port.take()
            port.socket.shutdown(socket.SHUT_RDWR)  # gone before it said T
            service._relay.finished.wait(2)
        service.disconnect()
        assert service.stream.relay is None
        paired.send(STATE, transport.encode_state(replace(INITIAL, sequence=1, stamp=.02, status=ACTIVE)))
        paired.wait(lambda: len(paired.seen[STATE]) == 2)
    finally:
        paired.close()


def test_a_controller_that_took_the_page_and_vanished_ends_the_page_link():
    paired = Paired()
    try:
        paired.send(INFO, transport.encode_info(BROWSER))
        paired.send(STATE, transport.encode_state(INITIAL))
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation
        with service.attach(service._link) as (_, channel_fd):
            port = local.DirectPort(os.dup(channel_fd), 2)
            port.take()
            port.send(b"T")
            service._relay.taken.wait(1)
            port.socket.shutdown(socket.SHUT_RDWR)  # gone with the socket's counts
            service._relay.finished.wait(2)
        service.disconnect()
        paired.wait(lambda: not paired.wire.connected)
        assert paired.ended.wait(2)
    finally:
        paired.close()


def test_record_counts_run_on_across_the_hand_over_without_a_gap_or_a_repeat():
    """Every record the service and the controller put on the link carries the
    next count of its direction: the page decrypts each with its own count, and
    a reused or skipped IV would fail the tag. Two pairings give two keys."""
    paired = Paired(records=True)
    other = Paired(records=True)
    try:
        paired.page.send(paired.wire.frames(INFO, transport.encode_info(BROWSER))[0])
        paired.page.send(paired.wire.frames(STATE, transport.encode_state(INITIAL))[0])
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation
        records = service.stream.records
        assert (records.received, records.sent) == (2, 0)  # the pairing's reply is not a record
        with service.attach(service._link) as (page_fd, channel_fd):
            port = local.DirectPort(os.dup(channel_fd), 2)
            record = port.take()
            assert record["keys"] == (records.read_key, records.write_key)
            assert (record["received"], record["sent"]) == (2, 0)
            link = PageLink.attached(os.dup(page_fd), record)
            port.send(b"T")
            # The controller reads the page's third record under count 2, and answers under count 0.
            paired.page.send(paired.wire.frames(STATE, transport.encode_state(INITIAL))[0])
            assert link.recv(1 << 16) == paired.wire.frames(STATE, transport.encode_state(INITIAL))[0]
            link.sendall(paired.wire.frames(REPLY, '{"id":1,"ok":true}')[0])
            assert paired.read() == (REPLY, '{"id":1,"ok":true}')
            assert (link.records.received, link.records.sent) == (3, 1)
            # The service answers through the controller: count 1 of the service's direction.
            paired.wire.publish(REPLY, '{"id":2,"ok":true}')
            packet = port.receive(2)
            assert packet[:1] == b"R"
            link.sendall(packet[1:])
            assert paired.read() == (REPLY, '{"id":2,"ok":true}')
            back = link.detach()
            back.pop("socket")
            port.send(b"B" + local._pack({**back, "sim": record["sim"], "omob": record["omob"]}))
        service.disconnect()
        assert service.stream.relay is None
        # Back with the service, the counts are the controller's: the next record is count 3.
        paired.wire.publish(REPLY, '{"id":3,"ok":true}')
        assert paired.read() == (REPLY, '{"id":3,"ok":true}')
        assert (service.stream.records.received, service.stream.records.sent) == (3, 3)
        assert (paired.page.sent, paired.page.received) == (3, 3)
        # Another pairing is another key, both ways.
        other.page.send(encode(INFO, transport.encode_info(BROWSER)))
        other.wait(lambda: other.simulation is not None)
        assert other.simulation.stream.records.read_key != records.read_key
        assert other.simulation.stream.records.write_key != records.write_key
    finally:
        paired.close()
        other.close()


# -- the controller's endpoint, where the host is -------------------------------


class Port:
    """The controller's channel as the endpoint sees it: what it says is kept,
    and nothing comes back."""

    def __init__(self):
        self._service, self.socket = socket.socketpair()
        self.socket.settimeout(2)
        self.inbox = local._Inbox(self.socket)
        self.said = []

    def send(self, packet):
        self.said.append(packet)

    def receive(self, wait=0.0):
        return self.inbox.receive(wait)


def controller():
    """The controller's pieces behind a page link nobody is on: the page's
    frames are put before the bus by the test."""
    port = Port()
    port.keep, page_end = socket.socketpair()  # the other end stays open: nobody is on it
    link = PageLink(ws.Connection.attached(page_end, b"", MAX_RECORD), None)
    page = WireBus()
    page.attach(link)
    bus = local.DirectBus(page, link, port, None)
    sim = local.DirectSimulation(bus, page, port, timeout=2)
    bus.simulation = sim
    return port, bus, sim


def test_one_state_to_the_host_and_one_command_to_the_page_without_a_document(monkeypatch):
    out = []
    monkeypatch.setattr(WireBus, "publish", lambda self, topic, text, **options: out.append((topic, text)))

    def unexpected(*_, **__):
        pytest.fail("a state or a receipt must reach the host as itself, not as a document")

    for field in ("encode_state", "decode_state", "encode_receipt", "decode_receipt"):
        monkeypatch.setattr(transport, field, unexpected)
    port, bus, sim = controller()
    # The page's description comes as its document, as on any wire; the state and the
    # receipts arrive as the contract's own objects and reach the host as themselves.
    bus.page._frames.append((INFO, transport.encode_info(BROWSER), True, False))
    bus.page._frames.append((STATE, INITIAL, False, False))
    bus.spin(.01)
    adapter = RemoteAdapter(bus, timeout_s=2)
    assert (adapter.info, adapter.state()) == (BROWSER, INITIAL)
    state = replace(INITIAL, sequence=1, stamp=.02, session=FRAME.session, status=ACTIVE)
    # A control the gate takes goes to the page as its frame, and the state after it
    # reaches the host as itself; one the gate refuses never reaches the page.
    def answer():
        time.sleep(0.05)
        receipt = Receipt(True, 1, None, 0.0, "sim", 1, FRAME.session, CONTROL)  # stamped as the state it answers
        for topic, value in ((RECEIPT, receipt), (STATE, state)):
            bus.page._frames.append((topic, value, False, False))
    threading.Thread(target=answer, daemon=True).start()
    assert adapter.command(FRAME).accepted
    assert adapter.advance() is not None
    assert adapter.state() == state
    assert [topic for topic, _ in out] == [COMMAND]
    assert out[0][1] == transport.encode_frame(FRAME, telemetry=None)
    assert "ctrl" in adapter.command(replace(FRAME, sequence=2, output={"ctrl": [1, 2]})).reason
    assert len(out) == 1
    assert sim.idle_marker() is None  # a command reached the page


def test_a_command_reaches_a_binary_page_as_the_same_frames_without_a_document(monkeypatch):
    """The host is in this process: what the page reads is what the text would have made of
    the command and its telemetry, and no text is made or read."""
    telemetry = {"metrics": {"error": 0.25}, "readback": {"vx": 1}, "calls": 2, "inference_ms": 1.5,
                 "compute_ms": 2.5, "receipt_ms": None, "claimedKeys": ("w",),
                 "sceneEvents": ({"kind": "ball", "x": 1.0},), "unknown": object()}
    document = {key: value for key, value in telemetry.items() if key != "unknown"}
    monkeypatch.setattr("omo.wire.omob.time.time", lambda: 7.0)
    sent = []
    monkeypatch.setattr(WireBus, "_write", lambda self, frame: sent.append(bytes(frame)))
    _port, bus, sim = controller()
    bus.page.seed_codec({"samples": {}, "generation": 1, "parameters": None, "seq": 0})
    sim._describe(transport.encode_info(BROWSER))
    sim._observe(INITIAL)
    text = transport.encode_frame(FRAME, telemetry=document)
    frame, shown, _ = transport.decode_relay_command(text)
    expected = b"".join(bytes(part) for part in bus.page.frames(COMMAND, transport.RelayCommand(text, frame, shown)))
    for name in ("encode_frame", "decode_relay_command"):
        monkeypatch.setattr(transport, name, lambda *_, **__: pytest.fail("a document was made"))
    sim._command(bus.encode_command(FRAME, telemetry=telemetry))
    assert b"".join(sent) == expected
    # The gate is the same one: a value that is not finite never reaches the page.
    sent.clear()
    sim._pending = None
    sim._command(bus.encode_command(replace(FRAME, output={"ctrl": [float("nan")]})))
    assert sent == []


def test_the_page_s_management_goes_to_the_service_and_its_frames_come_back():
    port, bus, sim = controller()
    bus.page._frames.append((INFO, transport.encode_info(BROWSER), True, False))
    bus.page._frames.append((MANAGE_REQUEST, '{"id":3,"op":"status"}', False, False))
    bus.spin(.01)
    assert [packet[:1] for packet in port.said] == [b"M"]
    assert port.said[0][1:] == bus.page.frames(MANAGE_REQUEST, '{"id":3,"op":"status"}')[0]


def test_repeated_heartbeats_with_a_large_camera_reach_the_host_once_and_a_fault_still_reaches_it():
    port, bus, sim = controller()
    bus.page._frames.append((INFO, transport.encode_info(BROWSER), True, False))
    initial = replace(INITIAL, sensors={"camera": (bytes(2 ** 20),)})
    bus.page._frames.append((STATE, initial, False, False))
    bus.spin(.01)
    adapter = RemoteAdapter(bus, timeout_s=2)
    assert adapter.state() == initial
    # Project compilation can outlast many page heartbeats: each repeats the sample.
    for _ in range(6):
        bus.page._frames.append((STATE, initial, False, False))
        bus.spin(.01)
        assert adapter.state() == initial
    # An invalid input on a repeated sample is news, and reaches the host as a fault.
    unreadable = replace(initial, inputs=(*initial.inputs, type(initial.inputs[0])(transport.UNREADABLE, False)))
    bus.page._frames.append((STATE, unreadable, False, False))
    bus.spin(.01)
    assert adapter.state().status == "fault" and "not readable" in adapter.state().reason


# -- the service's endpoint across runs ------------------------------------------


def test_a_launch_that_fails_after_the_hand_over_leaves_the_page_with_the_service():
    paired = Paired()
    try:
        paired.send(INFO, transport.encode_info(BROWSER))
        paired.send(STATE, transport.encode_state(INITIAL))
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation
        with pytest.raises(OSError, match="spawn failed"):
            with service.attach(service._link) as _:
                raise OSError("spawn failed")
        assert (service._host, service._relay, service.stream.relay) == (None, None, None)
        paired.send(STATE, transport.encode_state(replace(INITIAL, sequence=1, stamp=.02, status=ACTIVE)))
        paired.wait(lambda: len(paired.seen[STATE]) == 2)
    finally:
        paired.close()


def test_a_lease_revoked_under_a_run_ends_the_link_as_it_did_the_reads():
    paired = Paired()
    try:
        paired.send(INFO, transport.encode_info(BROWSER))
        paired.send(STATE, transport.encode_state(INITIAL))
        paired.wait(lambda: paired.simulation is not None and paired.simulation.status()["ready"])
        service = paired.simulation
        with service.attach(service._link) as (_, channel_fd):
            port = local.DirectPort(os.dup(channel_fd), 2)
            port.take()
            port.send(b"T")
            service._relay.taken.wait(1)
            paired.lease.revoked = True  # the SSH helper that authorized this origin went
            paired.wait(lambda: not paired.wire.connected, seconds=3)
        assert paired.ended.wait(2)
    finally:
        paired.close()


def test_stale_launch_leaves_no_controller_channel():
    page = WireBus()
    web = local.LocalSimulation(page, timeout=2)
    with pytest.raises(Refused):
        with web.attach(1):
            pytest.fail("accepted a page that is not there")
    assert web._host is None and web.stream is None


def test_the_channel_takes_only_the_service_s_own_packets():
    parent, child = socket.socketpair()
    with parent, child:
        child.sendall(local._LENGTH.pack(11) + b'{"op":"start"}')
        parent.settimeout(1)
        simulation = local.LocalSimulation.__new__(local.LocalSimulation)
        stream = local.PageStream.__new__(local.PageStream)
        stream.relay = local.Relay(parent, stream, simulation)
        with pytest.raises(OSError, match="not a packet"):
            stream.relay.recv(1)


@pytest.mark.parametrize("packet", [
    b"B\x80\x05", b"B" + local._pack(["not", "a", "record"]), b"q[]", b"q{", b"q" + local._pack([1]),
])
def test_a_packet_that_is_not_what_it_says_ends_the_page_link(packet):
    """A hand-back or a status the service cannot read is not guessed at: the link ends."""
    parent, child = socket.socketpair()
    with parent, child:
        local._send(child, packet)
        parent.settimeout(1)
        simulation = local.LocalSimulation.__new__(local.LocalSimulation)
        stream = local.PageStream.__new__(local.PageStream)
        stream.relay = relay = local.Relay(parent, stream, simulation)
        relay._status = Future()  # a status is being waited for, as a `Q` leaves it
        with pytest.raises(OSError, match="not readable"):
            relay.recv(1)


@pytest.mark.parametrize("packet", [
    b"g" + local._pack(["not", "a", "snapshot"]), b"g" + local._pack(([], [])),
    b"g" + local._pack(({"steps": 1}, [[1, 2]])),
])
def test_a_timing_snapshot_that_is_not_what_it_says_ends_the_page_link(packet):
    """A snapshot of the run's timings the service cannot read as rows is not guessed at."""
    parent, child = socket.socketpair()
    with parent, child:
        local._send(child, packet)
        parent.settimeout(1)
        simulation = local.LocalSimulation.__new__(local.LocalSimulation)
        stream = local.PageStream.__new__(local.PageStream)
        stream.relay = relay = local.Relay(parent, stream, simulation)
        relay._snapshot = Future()  # a snapshot is being waited for, as a `G` leaves it
        with pytest.raises(OSError, match="not readable"):
            relay.recv(1)


def test_a_timing_snapshot_crosses_the_channel_as_plain_rows():
    parent, child = socket.socketpair()
    with parent, child:
        row = Step(1, 1, 1, 0.0, 1.5, 20.0, 2.0, 3.0, 1.0, 2, 4.0, 5.0, 30.0, False, "completed")
        local._send(child, b"g" + local._pack(({"steps": 1}, [astuple(row)])))
        parent.settimeout(1)
        simulation = local.LocalSimulation.__new__(local.LocalSimulation)
        stream = local.PageStream.__new__(local.PageStream)
        stream.relay = relay = local.Relay(parent, stream, simulation)
        relay._snapshot = Future()
        with pytest.raises(TimeoutError):  # dealt with: the reader looks at the page again
            relay.recv(1)
        assert relay._snapshot.result() == ({"steps": 1}, [row])


def test_the_endpoint_state_round_trips_whole():
    state = replace(INITIAL, sequence=13, stamp=.26, session="s", status=ACTIVE,
                    sim_data={"ctrl": (3.0,)}, parameters={"speed": 4.0},
                    sensors={"cam": (b"\x00" * 8,)}, controls=(), paused=True)
    parsed = transport.decode_state(transport.encode_state(state))
    _, bus, sim = controller()
    sim.info, sim.state, sim._session, sim._last = BROWSER, parsed, "s", replace(FRAME, sequence=13)
    sim._command_count, sim._epoch, sim._offset, sim._pending = 5, 3, 2, replace(FRAME, sequence=14)
    _, other_bus, other = controller()
    other.restore(sim.export())
    assert (other.info, other.state, other._session, other._last, other._command_count) == (
        BROWSER, state, "s", replace(FRAME, sequence=13), 5)
    assert (other._epoch, other._offset, other._pending) == (3, 2, replace(FRAME, sequence=14))


# -- the channel's framing ---------------------------------------------------------


def test_oversized_controller_prefix_never_reads_the_body():
    parent, child = socket.socketpair()
    with parent, child:
        child.sendall(local._LENGTH.pack(local.MAX_FRAME_BYTES + 1))
        parent.settimeout(.5)
        with pytest.raises(ValueError, match="size"):
            local._Inbox(parent).receive()


class Foreign:
    pass


def test_only_the_service_s_own_state_classes_load_from_the_channel():
    parent, child = socket.socketpair()
    with parent, child:
        local._send(parent, pickle.dumps(Foreign()))
        with pytest.raises(pickle.UnpicklingError):
            local._unpack(local._Inbox(child).receive())


def test_coalesced_packets_are_delivered_one_per_receive_without_another_write():
    parent, child = socket.socketpair()
    with parent, child:
        inbox = local._Inbox(parent)
        assert inbox.receive(0) is None
        parent.settimeout(.3)
        child.sendall(b"".join(local._LENGTH.pack(len(item)) + item for item in (b"O", b"T", b"X")))
        assert [inbox.receive(0) for _ in range(3)] == [b"O", b"T", b"X"]
        assert inbox.receive(0) is None


@pytest.mark.parametrize("partial", [b"\x00", local._LENGTH.pack(3) + b"ab"])
def test_partial_packet_does_not_lose_its_progress_timeout(partial):
    parent, child = socket.socketpair()
    with parent, child:
        parent.settimeout(.05)
        inbox = local._Inbox(parent)
        child.sendall(local._LENGTH.pack(1) + b"T" + partial)
        assert inbox.receive() == b"T"
        with pytest.raises(socket.timeout):  # its own class before Python 3.10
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
