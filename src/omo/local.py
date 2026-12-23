"""The page link of the paired service, and the controller process that takes it for a run.

Without a run the service reads the page itself: the records over OMO's own
WebSocket (:mod:`omo.wire.page`), decoded by the :class:`omo.wire.bus.WireBus`
into the Keeper's management and the simulation endpoint's page side. A run
starts, and the one thread that reads hands the socket to the controller
process at a frame boundary — with the records' keys and counts and the
endpoint's state — and from then on reads the controller's relay instead: the
page's management frames come off it, and the device's answers go onto it.
The controller computes on the page's states and answers it directly;
nothing of a control period crosses a process boundary. When the run ends the
controller hands the socket back with what it counted and what it saw, and
the service reads the page again.

The private channel between the two is a socketpair the controller inherits.
One reader at each end, the writes serialized; a packet is one byte saying
what it is, then its body:

.. table::
   :widths: 14 22 64

   ===============  ====================  ==========================================================
   packet           way                   what
   ===============  ====================  ==========================================================
   ``O`` state      service → controller  first: the record keys and counts, the endpoint's state
   ``T``            controller → service  the socket is the controller's from here; gone without
                                          ``B``, the page link ends rather than guess a count
   ``R`` frames     service → controller  the device's frames for the page, encoded
   ``M`` frames     controller → service  the page's management frames, encoded
   ``Q`` / ``q``    both                  the endpoint's status, asked and answered
   ``G`` / ``g``    both                  the run's timings as the controller's endpoint recorded
                                          them, asked and answered (``hil.timing`` rows as
                                          plain tuples)
   ``X`` / ``A``    both                  a reset asked of the controller; confirmed
   ``X`` / ``N``    both                  ... or refused, with the reason
   ``B`` state      controller → service  last: the counts, the endpoint's state and what it
                                           recorded of the run's timings; the socket is the
                                           service's again
   ===============  ====================  ==========================================================

A controller that dies before ``T`` changed nothing: the service resumes the
page from its own counts. One that dies after it, without ``B``, leaves counts
nobody knows — the page link is closed, and the page reconnects and reads the
run's record.
"""

from __future__ import annotations

import io
import json
import os
import pickle
import queue
import select
import selectors
import socket
import struct
import sys
import threading
import time
from collections.abc import Callable
from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeout
from contextlib import contextmanager, suppress
from dataclasses import astuple
from pathlib import Path

from botlab.hil.protocol import MAX_FRAME_BYTES

from . import contract, transport
from ._errors import AdapterError
from .bus import INFO, MANAGE_REQUEST, RECEIPT, STATE, MemoryBus
from .hil.timing import HilTiming, Step
from .manage import Refused
from .remote import RemoteAdapter
from .web_sim import WebSimulation
from .wire import ws
from .wire.bus import FrameTooLarge, WireBus
from .wire.page import PageLink
from .wire.records import Records

_LENGTH = struct.Struct("!I")
_CLASSES = {cls.__name__: cls for cls in (
    contract.AdapterInfo, contract.RobotState, contract.Receipt, contract.CommandFrame,
    contract.InputStatus, contract.JointSample, contract.ImuSample,
)}
#: How long the reader of the page link waits before it looks at the link again.
_POLL = 0.05
#: How long the keeper's thread waits for that reader to let go of the page,
#: for the controller to give it back, and for an answer over the channel.
_TAKE = 2.0
#: How long the reader of a controller's relay waits before it looks at the page's lease again.
_LEASE = 0.2
#: Bounds on what one realtime ``DirectBus.spin`` drains at once, so a page
#: that keeps sending still lets the host return; a stalled socket's backlog
#: is still emptied in one turn.
_DRAIN_PACKETS = 64
_DRAIN_READS = 64
_DRAIN_FRAMES = 4096
#: How long the management thread waits for the timings a run's controller recorded.
_SNAPSHOT = 1.0


@contextmanager
def hil_cpus():
    """Keep the service and its controllers on the small cores of asymmetric Linux boards.

    Models run on the NPU, so the big cores stay free for the robot's other software.
    Start the service under ``taskset`` to choose the cores yourself.

    Only narrow the launching thread's allowed set. New gateway threads and the
    host inherit that set. Never change priorities, other services or governors.
    """
    previous = None
    if sys.platform == "linux":
        try:
            allowed = os.sched_getaffinity(0)
            capacity = {
                n: int(Path(f"/sys/devices/system/cpu/cpu{n}/cpu_capacity").read_text())
                for n in allowed
            }
            least = min(capacity.values())
            # Allow a near-equal small cluster, leave homogeneous or very small
            # CPU sets alone. Missing topology means no preference.
            small = {n for n, value in capacity.items() if value * 3 <= least * 4}
            if least > 0 and 2 <= len(small) < len(allowed):
                os.sched_setaffinity(0, small)
                previous = allowed
        except (AttributeError, OSError, ValueError):
            pass
    try:
        yield
    finally:
        if previous is not None:
            with suppress(OSError):
                os.sched_setaffinity(0, previous)


class _StateReader(pickle.Unpickler):
    """Only the service's own records of the endpoint, over the channel its child inherited."""

    def find_class(self, module, name):
        if module == contract.__name__ and name in _CLASSES:
            return _CLASSES[name]
        raise pickle.UnpicklingError("unexpected type in the page link's state")


def _pack(value) -> bytes:
    return pickle.dumps(value, protocol=5)


def _unpack(packet) -> dict:
    return _StateReader(io.BytesIO(packet)).load()


def _send(sock, body) -> None:
    if len(body) > MAX_FRAME_BYTES:
        raise FrameTooLarge("a packet of the controller's channel exceeds the gateway frame limit")
    sock.sendall(_LENGTH.pack(len(body)) + body)


class _Inbox:
    """One read for common packets. Keep any following one in order."""

    def __init__(self, sock):
        self.sock = sock
        self.tail = b""

    def receive(self, wait=None):
        sock = self.sock
        data = self.tail
        if not data:
            if not select.select([sock], [], [], wait)[0]:
                return None
            # Single reader on a POSIX socketpair. A timed recv would poll
            # the same descriptor again after select has reported readiness.
            data = os.read(sock.fileno(), 65536)
            if not data:
                raise EOFError
        if len(data) < _LENGTH.size:
            data = self._complete(data, _LENGTH.size)
        length, = _LENGTH.unpack_from(data)
        if not 0 < length <= MAX_FRAME_BYTES:
            raise ValueError("invalid packet size on the controller's channel")
        end = _LENGTH.size + length
        if len(data) < end:
            data = self._complete(data, end)
        self.tail = data[end:]
        return data[_LENGTH.size:end]

    def _complete(self, data, end):
        # Large or fragmented packets retain the socket's progress timeout.
        result = bytearray(data)
        while len(result) < end:
            chunk = self.sock.recv(end - len(result))
            if not chunk:
                raise EOFError
            result.extend(chunk)
        return result


# -- the service's side ----------------------------------------------------------


class _Handing(Exception):
    """(the reader's own) A hand-over is asked for: the page is let go of now."""


class PageStream:
    """What the service's WireBus reads and writes on the page link.

    Without a run it is the page's records, and the gateway's stream under it
    is asked of its lease on every read and write. While a controller process
    has the socket it is the controller's relay. The switch is made by the one
    thread that reads, between two reads, so nothing half-read is lost; a
    hand-over asked for while that thread waits is seen within ``_POLL``.
    """

    def __init__(self, stream) -> None:
        self._stream = stream
        inner = stream.websocket  # the gateway's WebSocketStream: the records, or the connection on a route without them
        self.records: Records | None = inner if isinstance(inner, Records) else None
        self.connection: ws.Connection = inner.socket if self.records is not None else inner
        self.relay: Relay | None = None
        self._left: memoryview | None = None
        self._timeout: float | None = None
        self._handing: Relay | None = None
        self._handed: queue.Queue = queue.Queue()  # what the reader took off the page, for the keeper's thread
        self._lost: str | None = None
        self.grant = getattr(stream, "grant", None)  # the browser's lease, as the gateway under it holds it

    def settimeout(self, timeout) -> None:
        self._timeout = timeout

    def check_lease(self) -> None:
        """The page's lease, as the gateway under it holds it — while a controller has the
        socket too: a grant revoked meanwhile ends the run's link as it did the reads."""
        if self._lost is not None:
            raise OSError(self._lost)
        self._stream.check_lease()

    def recv(self, bufsize: int) -> bytes:
        while True:
            if self._left is not None:
                left, self._left = self._left, None
                if len(left) > bufsize:
                    self._left = left[bufsize:]
                return bytes(left[:bufsize])
            self.check_lease()
            relay = self.relay
            if relay is not None:
                data = relay.recv(self._timeout)
            else:
                try:
                    data = self._page()
                except _Handing:
                    self._switch()
                    raise TimeoutError from None  # dealt with; the caller reads on, from the relay
            self.check_lease()
            self._left = memoryview(data)

    def _page(self) -> bytes:
        """The page's next record within the stream's timeout; the link is
        looked at between short waits, so a hand-over asked for meanwhile is
        seen in time (:class:`_Handing`)."""
        limit = None if self._timeout is None else time.monotonic() + self._timeout
        while True:
            if self._handing is not None:
                raise _Handing
            wait = _POLL if limit is None else min(_POLL, limit - time.monotonic())
            try:
                if self.records is None:
                    return self.connection.recv(max(0.0, wait))
                return self.records.recv(max(0.0, wait))
            except TimeoutError:
                if limit is not None and time.monotonic() >= limit:
                    raise

    def sendall(self, data) -> None:
        self.check_lease()
        relay = self.relay
        if relay is not None:
            relay.sendall(data)
            return
        data = bytes(data)
        if len(data) > MAX_FRAME_BYTES:
            raise OSError("gateway frame exceeds the frame limit")
        # The connection as it stands now — the gateway's, or one taken back from a controller.
        if self.records is None:
            self.connection.send(data)
        else:
            self.records.send(data)

    def shutdown(self, *_args) -> None:
        self.close()

    def close(self) -> None:
        if self.relay is not None:
            self.relay.close()
        self.connection.finish()
        self._stream.close()

    # -- changing hands ------------------------------------------------------

    def hand_over(self, relay: Relay) -> None:
        """(the keeper's thread) Ask the reader to take the page link off for
        the controller and read ``relay`` from here on; ``take`` collects it."""
        self._handing = relay

    def take(self, timeout: float):
        """(the keeper's thread) What the reader took off the page: the link
        as it stands, or ``None`` when the page was already gone."""
        try:
            return self._handed.get(timeout=timeout)
        except queue.Empty:
            self._handing = None  # too late: the page is read on as before
            raise TimeoutError from None

    def _switch(self) -> None:
        """(the reader) The page link comes off here for the controller, and
        the relay goes on in its place."""
        relay, self._handing = self._handing, None
        try:
            state = PageLink(self.connection, self.records).detach()
        except ws.Closed:
            state = None  # the page was closing: nothing to hand over
        if state is not None:
            self.relay = relay
        self._handed.put(state)

    def resume(self, link: PageLink) -> None:
        """The page is read and written again from here, on ``link`` — the one
        the controller gave back, or the one it never took."""
        self.connection, self.records = link.connection, link.records
        self.relay = None

    def lose(self, reason: str) -> None:
        """The link cannot be read on: nobody knows where its counts stand."""
        self._lost = reason


class Relay:
    """The service's end of a controller's channel, as the page link looks
    while the controller has the socket.

    ``recv`` hands over the page's management frames and deals with the
    controller's other packets itself: ``T``, the answers to ``Q``, ``G`` and
    ``X``, and ``B`` — the last of which puts the page back under the stream,
    so ``recv`` ends in a ``TimeoutError`` and the reader finds it."""

    def __init__(self, sock, stream: PageStream, simulation) -> None:
        self.sock = sock
        self.stream = stream
        self.simulation = simulation
        self.inbox = _Inbox(sock)
        self.taken = threading.Event()
        self.finished = threading.Event()
        self.closed = False
        self._writing = threading.Lock()
        self._status: Future | None = None
        self._snapshot: Future | None = None

    def send(self, packet: bytes) -> None:
        with self._writing:
            _send(self.sock, packet)

    def sendall(self, data) -> None:
        """The device's frames, for the controller to put on the page as they are."""
        self.send(b"R" + bytes(data))

    def ask(self, packet: bytes, timeout: float, *, snapshot: bool = False):
        """Ask the controller and wait for its answer: the endpoint's status
        (``Q``), or the timings it recorded (``G``). Only the management thread asks."""
        future: Future = Future()
        if snapshot:
            self._snapshot = future
        else:
            self._status = future
        try:
            self.send(packet)
            try:
                return future.result(timeout)
            except FutureTimeout as error:
                raise Refused("the controller did not answer in time") from error
        except OSError as error:
            raise Refused(f"the controller is gone: {error}") from error
        finally:
            if snapshot:
                self._snapshot = None
            else:
                self._status = None

    def recv(self, timeout):
        # A reader that waits without limit still looks at the page's lease now and then,
        # as it did after every page heartbeat: a grant revoked under a run ends the link.
        try:
            packet = self.inbox.receive(_LEASE if timeout is None else min(timeout, _LEASE))
        except EOFError:
            if not self.simulation._controller_gone():
                raise OSError("the controller's channel ended") from None
            raise TimeoutError from None  # dealt with: the page is back under the stream, or lost
        except (OSError, ValueError):  # a closed socket is EBADF to read and no descriptor to select
            if not self.closed:
                raise
            raise TimeoutError from None  # closed under this reader: the stream has moved on
        if packet is None:
            raise TimeoutError
        head, body = packet[:1], packet[1:]
        try:
            if head == b"M":
                return body
            if head == b"T":
                self.taken.set()
            elif head == b"q":
                if self._status is not None:
                    status = json.loads(body)
                    if not isinstance(status, dict):
                        raise ValueError("the status is not an object")
                    self._status.set_result(status)
            elif head == b"g":
                # An answer to a timing ask that timed out already is dropped, not set on the next.
                future = self._snapshot
                if future is not None and not future.done():
                    snapshot = _unpack(body)
                    if snapshot is not None:
                        details, rows = snapshot
                        if not isinstance(details, dict):
                            raise ValueError("the timing snapshot has no details")
                        snapshot = details, [Step(*values) for values in rows]
                    future.set_result(snapshot)
            elif head in (b"A", b"N"):
                self.simulation._reset_answered(head == b"A", body.decode("utf-8"))
            elif head == b"B":
                record = _unpack(body)
                if not isinstance(record, dict):
                    raise ValueError("the hand-back is not a record")
                self.simulation._hand_back(record)
                self.finished.set()
            else:
                raise OSError(f"[omo] what came from the controller is not a packet: {head!r}")
        except OSError:
            raise
        except (ValueError, EOFError, TypeError, pickle.UnpicklingError) as error:  # not what it says
            raise OSError(f"[omo] the controller's {head.decode('ascii', 'replace')} packet is not readable: {error}") from error
        raise TimeoutError

    def close(self) -> None:
        self.closed = True
        with suppress(OSError):
            self.sock.shutdown(socket.SHUT_RDWR)
        with suppress(OSError):
            self.sock.close()


class LocalSimulation(WebSimulation):
    """The paired service's simulation endpoint across runs, and the
    hand-over of the page link to each run's controller process.

    The page is read by the service's own thread while no run is going.
    :meth:`attach` hands the link to the controller process a run starts, and
    from then on the endpoint's state lives there: status and resets are asked
    of it over the private channel, and when the run ends it hands the state
    and the link back. The Keeper keeps one connection identity throughout —
    the service's WireBus keeps its stream; only what the stream reads changes.
    """

    def __init__(self, page, *, timeout):
        super().__init__(None, page, timeout=timeout)
        self._host = None  # the controller's channel, this end
        self._owner = None  # No samples until the child has finished importing.
        self._reset_done = None
        self._relay: Relay | None = None
        self._handed: dict | None = None  # the page link as this side last had it

    @property
    def stream(self) -> PageStream | None:
        return self.page.stream

    def _emit(self, topic, value, *, original=None):
        """Nothing leaves the service's endpoint: a host in this process would
        read the page itself, and one in another process has an endpoint of
        its own, handed over with the link."""

    @contextmanager
    def attach(self, connection):
        """Hand the page link to a controller process. Yields ``(page
        descriptor, channel descriptor)`` for it to inherit; the channel is
        this endpoint's from then on, until :meth:`disconnect`."""
        with self._lock:
            self.check_ready()
            stream = self.page.stream
            if stream is None or self._link != connection or not self.page.is_current(connection):
                raise Refused("the simulation page disconnected")
            if self._host is not None or stream.relay is not None:
                raise Refused("the simulation already has a control host")
            self._reset_done = None
        service, child = socket.socketpair()
        relay = Relay(service, stream, self)
        stream.hand_over(relay)
        try:
            state = stream.take(_TAKE)
            if state is None:
                raise Refused("the simulation page disconnected")
        except TimeoutError:
            service.close()
            child.close()
            raise Refused("the page link did not hand over to the controller") from None
        except BaseException:
            service.close()
            child.close()
            raise
        self._handed, self._host, self._owner, self._relay = state, service, connection, relay
        relay.send(b"O" + _pack(self._record(state)))
        try:
            yield (state["socket"].fileno(), child.fileno())
        except BaseException:
            # No controller came: the page is this endpoint's again, as it was. Closing the
            # channel wakes the reader, which is waiting on it for the controller's first word.
            with self._lock:
                self._host = self._owner = None
                self._reset_done = None
                relay_ = self._relay
                self._relay = None
            self._give_back(state)
            if relay_ is not None:
                relay_.close()
            raise
        finally:
            child.close()

    def _record(self, state: dict) -> dict:
        """The hand-over record: the link's counts and the endpoint as it stands."""
        return {
            **{key: value for key, value in state.items() if key != "socket"},
            "timeout": self.timeout, "link": self._link,
            "sim": self.export(), "omob": self.page.export_codec(),
            # The Keeper's run records this run's timings: the controller's endpoint
            # forwards the controls from here on, so it does the recording.
            "timing": self._timing is not None,
        }

    def timing_snapshot(self):
        """The run's timings, as the base endpoint's — except that a run's controls
        are the controller process's to forward: they are asked of it, for no
        longer than a control step, so that a controller still loading its model
        does not hold up a stop for diagnostics."""
        with self._lock:
            relay = self._relay if self._host is not None else None
            relay = relay if relay is not None and relay.taken.is_set() else None
        if relay is None:
            return super().timing_snapshot()
        try:
            return relay.ask(b"G", _SNAPSHOT, snapshot=True)
        except Refused:
            return None

    def _take_timing(self, record: dict) -> None:
        """(the reader, under the lock) What the controller's endpoint recorded is
        the run's recording from here; the Keeper saves it once the run has ended."""
        timing, recorded = self._timing, record.get("timing")
        if timing is not None and recorded is not None:
            timing.restore(recorded)

    def _give_back(self, state: dict) -> None:
        """The page is this endpoint's again, from ``state`` — as this side
        had it, or as the controller gave it back."""
        stream = self.stream
        if stream is not None:
            stream.resume(PageLink.attached(state["socket"], state))

    def _hand_back(self, record: dict) -> None:
        """(the reader) The controller is done: the endpoint stands as it saw
        it, and the page is read again from where it stopped."""
        if record.get("closed"):
            with self._lock:
                self._take_timing(record)  # what was recorded is kept though the link is not
            if self.stream is not None:
                self.stream.lose("the page disconnected under the controller")
            return
        with self._lock:
            self.restore(record["sim"])
            self._take_timing(record)
            self.page.seed_codec(record["omob"])
            # The controller let go of its descriptor; the socket is this process's still.
            self._give_back({**record, "socket": self._handed["socket"]})

    def _controller_gone(self) -> bool:
        """(the reader) The controller's channel ended without a hand-back.
        Before it ever took the socket nothing changed, and the page is read
        on as it was; after it, the counts are the controller's and
        unknowable — the page link ends rather than guess an IV. ``False`` when
        there was no controller to end: the channel is not one to read on."""
        relay, state = self._relay, self._handed
        stream = self.stream
        if relay is None or state is None:
            # No controller to end. If the page is back under the stream already — a launch
            # that failed after the hand-over — this is only the channel closing behind it.
            return stream is not None and stream.relay is None
        relay.finished.set()
        if not relay.taken.is_set():
            with self._lock:
                self._give_back(state)
        else:
            with suppress(OSError):
                state["socket"].close()
            if self.stream is not None:
                self.stream.lose("the controller ended with the page link")
        return True

    def _reset_answered(self, confirmed: bool, reason: str) -> None:
        with self._lock:
            done, self._reset_done = self._reset_done, None
        if done is not None:
            if confirmed:
                done.set_result(None)
            else:
                done.set_exception(Refused(reason))

    def request_reset(self, connection):
        """Ask the controller for a reset: it holds the endpoint's state, and
        confirms — or says why not — once the host takes it at a step's boundary."""
        with self._lock:
            relay = self._relay
            if (relay is None or self._host is None or self._owner != connection
                    or self._link != connection or self._reset_done is not None):
                raise Refused("the current simulation cannot be reset now")
            self._reset_done = done = Future()
            try:
                relay.send(b"X")
            except OSError as error:
                self._reset_done = None
                raise Refused(f"the controller is gone: {error}") from error
        try:
            done.result(timeout=self.timeout + 1)
        except FutureTimeout as error:
            raise Refused("the controller did not confirm the reset in time") from error

    def status(self):
        with self._lock:
            relay = self._relay if self._host is not None else None
        if relay is None:
            return super().status()
        return relay.ask(b"Q", self.timeout + 1)

    def disconnect(self):
        """The run is over. The channel ends once the controller gave the link
        back — or is gone without taking it — and what waited on it is told."""
        with self._lock:
            self._host = self._owner = None
            done, self._reset_done = self._reset_done, None
            relay = self._relay
            if done is not None:
                done.set_exception(Refused("the controller disconnected during reset"))
        if relay is None:
            return
        relay.finished.wait(_TAKE)
        with self._lock:
            self._relay = None
        relay.close()


# -- the controller's side ---------------------------------------------------------


class DirectPort:
    """The controller's end of the channel to the service."""

    def __init__(self, fd: int, timeout: float):
        os.set_inheritable(fd, False)
        self.socket = socket.socket(fileno=fd)
        self.socket.settimeout(timeout)
        self.inbox = _Inbox(self.socket)
        self._writing = threading.Lock()

    def take(self) -> dict:
        """The hand-over record — the service's first word."""
        packet = self.inbox.receive()
        if packet is None or packet[:1] != b"O":
            raise AdapterError("the service did not hand over the page link")
        return _unpack(packet[1:])

    def send(self, packet: bytes) -> None:
        with self._writing:
            _send(self.socket, packet)

    def receive(self, wait=0.0):
        return self.inbox.receive(wait)

    def close(self) -> None:
        self.socket.close()


class DirectBus(MemoryBus):
    """The host's bus where the controller process owns the page link.

    Publications queue as on any MemoryBus and are handed over by ``spin``;
    time is the wall clock's, as a host that waits on a page needs; and a
    spin reads the page and the service until something is handed over. The
    page's frames go to the simulation endpoint in this process, which hands
    the host what it read as the contract's own objects; the page's
    management frames go to the service over the channel, and the device's
    answers come back the same way to the page.
    """

    def __init__(self, page: WireBus, link: PageLink, port: DirectPort, simulation) -> None:
        super().__init__()
        self.page, self.link, self.port, self.simulation = page, link, port, simulation
        self.reset_requested = None
        self._late: dict[str, object] = {}  # said before anyone listened: told to the first who does
        self._selector = selectors.PollSelector()
        self._selector.register(link.connection.socket, selectors.EVENT_READ)
        self._selector.register(port.socket, selectors.EVENT_READ)

    @property
    def now(self) -> float:
        return time.monotonic()

    def encode_command(self, frame, *, telemetry=None):
        """A control for the endpoint in this process, which gates it and
        writes it on the page's wire: no document in between."""
        if frame.kind != contract.CONTROL or not self.page.binary:
            return transport.encode_frame(frame, telemetry=telemetry)
        return transport.RelayCommand("", frame, transport.displayed(telemetry))

    def publish(self, topic: str, text, *, keep: bool = False) -> None:
        """A kept message is for whoever joins late, as on any bus. One that is
        not kept, published before anyone listened — the page's state as the
        endpoint announces it — is told to the first subscriber all the same:
        the host joins after the endpoint here, not before."""
        if keep or self._subscribers.get(topic):
            super().publish(topic, text, keep=keep)
        else:
            self._late[topic] = text

    def subscribe(self, topic: str, callback, *, keep: bool = False) -> None:
        super().subscribe(topic, callback, keep=keep)
        if topic in self._late:
            self._queue.append((callback, self._late.pop(topic)))

    def spin(self, seconds: float) -> None:
        if not seconds > 0:
            raise ValueError(f"seconds must be positive, not {seconds!r}")
        if self._deliver():
            return
        sim = self.simulation
        if sim is not None and sim._clock is not None:
            self._spin_realtime(seconds)
            return
        limit = time.monotonic() + seconds
        page_socket = self.link.connection.socket
        while True:
            # What was read with what came before it waits in a buffer, not on a
            # socket: a packet in the inbox, a frame in the framer, a message not
            # yet handed over. None of those is news to a selector.
            if self.port.inbox.tail:
                self._served()
            elif self.link.pending:
                self.page._read(self.link, 0)
            elif self.page._frames:
                self.page._hand_over()
            else:
                left = limit - time.monotonic()
                if left <= 0:
                    return
                ready = self._selector.select(left)
                if not ready:
                    return
                for key, _ in ready:
                    if key.fileobj is page_socket:
                        self.page._read(self.link, 0)
                    else:
                        self._served()
            if self._deliver():
                return

    @staticmethod
    def _ready(sock) -> bool:
        try:
            return bool(select.select([sock], [], [], 0)[0])
        except (OSError, ValueError):
            return False

    def _spin_realtime(self, seconds: float) -> None:
        """In realtime, empty what has already arrived and deliver only the
        newest state; intermediate states were fixed-header checked as they
        arrived. Both links are served within one bound, so a page that keeps
        sending still lets the host return."""
        sim = self.simulation
        page = self.page
        limit = time.monotonic() + seconds
        while True:
            sim._defer_delivery = True
            try:
                capped = self._drain_realtime()
            finally:
                sim._defer_delivery = False
            sim._deliver_if_due()
            if self._deliver():
                return
            if capped:
                return
            left = limit - time.monotonic()
            if left <= 0:
                return
            if not page.connected and not page._frames:
                # Only the service is left to watch; the page's closed socket
                # must not keep the selector from serving it.
                try:
                    ready = select.select([self.port.socket], [], [], left)[0]
                except (OSError, ValueError):
                    return
                if not ready:
                    return
                continue
            try:
                ready = self._selector.select(left)
            except (OSError, ValueError):
                return
            if not ready:
                return

    def _drain_realtime(self) -> bool:
        """Take everything already waiting on the service channel and the
        page link up to one turn's bound. ``True`` when the bound stopped the
        drain with more still waiting."""
        page = self.page
        packets = reads = frames = 0
        while True:
            served = False
            while packets < _DRAIN_PACKETS:
                if self.port.inbox.tail or self._ready(self.port.socket):
                    self._served()
                    packets += 1
                    served = True
                else:
                    break
            if packets >= _DRAIN_PACKETS and (
                    self.port.inbox.tail or self._ready(self.port.socket)):
                return True
            if page._frames:
                while page._frames and frames < _DRAIN_FRAMES:
                    page._hand_over()
                    frames += 1
                    served = True
                if page._frames:
                    return True
            if page.connected:
                if self.link.pending:
                    if reads >= _DRAIN_READS:
                        return True
                    if page._read(self.link, 0):
                        reads += 1
                        served = True
                        continue
                elif self._ready(self.link.connection.socket):
                    if reads >= _DRAIN_READS:
                        return True
                    if page._read(self.link, 0):
                        reads += 1
                        served = True
                        continue
            if not served:
                return False

    def _served(self) -> None:
        """One packet of the service's."""
        packet = self.port.receive()
        if packet is None:
            return
        head, body = packet[:1], packet[1:]
        if head == b"R":
            self.link.sendall(body)
        elif head == b"Q":
            self.port.send(b"q" + json.dumps(self.simulation.status()).encode("utf-8"))
        elif head == b"G":
            # The endpoint's lock gives references only, and finished rows do not change:
            # the tuples are made outside it, on this thread and not the page's.
            snapshot = self.simulation.timing_snapshot()
            self.port.send(b"g" + _pack(None if snapshot is None else (
                snapshot[0], [astuple(row) for row in snapshot[1]])))
        elif head == b"X":
            self._asked_reset()
        else:
            raise AdapterError(f"[omo] what came from the service is not a packet: {head!r}")

    def _asked_reset(self) -> None:
        """The page asked the service for a reset: the endpoint here says whether
        one may start, and the host takes it at its next physics wait."""
        sim = self.simulation
        with sim._lock:
            reason = sim._issue()
            if reason is None and sim._session is None:
                reason = "the controller holds no session to reset"
            if reason is None and sim._stop:
                reason = "reset required after stop"
        if reason:
            self.port.send(b"N" + reason.encode("utf-8"))
            return
        self.reset_requested = self._confirm_reset

    def _confirm_reset(self) -> None:
        self.reset_requested = None
        self.port.send(b"A")


class DirectSimulation(WebSimulation):
    """The simulation endpoint in the controller process: the page is read
    here, and what it says is handed to the host in this process — as the
    contract's own objects, never through a document or a socket."""

    #: The host's numbers for the step in hand, once there is a host: it is in
    #: this process, and tells the page its numbers only now and then.
    record = None

    def __init__(self, bus, page, port, *, timeout):
        super().__init__(bus, page, timeout=timeout)
        self.port = port
        page.subscribe(MANAGE_REQUEST, self._manage)

    def _step_record(self):
        return self.record() if self.record is not None else None

    def _emit(self, topic, value, *, original=None):
        if topic == STATE:
            self.bus.publish(STATE, value)
        elif topic == INFO:
            self.bus.publish(INFO, value, keep=True)
        else:
            self.bus.publish(RECEIPT, value)

    def _manage(self, text) -> None:
        """The page asks the device something: the service answers, over the channel."""
        for frame in self.page.frames(MANAGE_REQUEST, text):
            self.port.send(b"M" + frame)


def run_direct(project, service_fd: int, page_fd: int, *, timeout: float, seconds,
               describe: Callable, run: Callable) -> int:
    """``omo wire host`` behind the paired service: the page link handed over,
    the endpoint and the host in this process, the device's management
    relayed to the service.

    ``describe(host)`` says what runs; ``run(host, seconds)`` runs it and
    returns the exit status. Whatever ends the run, the link goes back to the
    service first — with the counts and the endpoint's state — and the page's
    socket is let go of without a shutdown, which would end the page's link
    for the service too.
    """
    from .host import ControlHost

    port = DirectPort(service_fd, timeout)
    state = port.take()
    link = PageLink.attached(page_fd, state)
    page = WireBus()
    page.attach(link)
    page.connection = state["link"]
    page.seed_codec(state["omob"])
    port.send(b"T")
    bus = DirectBus(page, link, port, None)
    sim = DirectSimulation(bus, page, port, timeout=state["timeout"])
    bus.simulation = sim
    sim.restore(state["sim"])
    # The Keeper's run records this run's timings, and this endpoint forwards the controls.
    timing = HilTiming() if state.get("timing") else None
    if timing is not None:
        sim.set_timing(timing)
    sim.announce()
    try:
        adapter = RemoteAdapter(bus, timeout_s=timeout)
        with ControlHost(project, adapter=adapter) as host:
            # Every step's numbers reach the board's record, whatever the page is told.
            sim.record = host.record
            describe(host)
            print(f"adapter: {adapter.target_id} on the page link the service handed over", flush=True)
            return run(host, seconds, terminate=True)
    finally:
        _hand_back(port, page, sim, link, timing)
        PageLink.release(link.connection.socket)
        port.close()


def _hand_back(port: DirectPort, page: WireBus, sim: DirectSimulation, link: PageLink, timing=None) -> None:
    """The run is over, or never began: the page link goes back to the service
    with the counts and the endpoint's state. From here the socket is not
    touched again."""
    try:
        state = link.detach()
        state.pop("socket")  # this process's hold on it is let go of, never shut down
        state["sim"], state["omob"] = sim.export(), page.export_codec()
    except ws.Closed:
        state = {"closed": True}  # the page is gone: the service drops the link
    if timing is not None:
        state["timing"] = timing.export()  # the service's run keeps it, link or no link
    try:
        port.send(b"B" + _pack(state))
    except OSError:
        pass  # the service is gone too: nothing to hand back to
