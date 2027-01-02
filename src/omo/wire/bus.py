"""A :class:`omo.bus.Bus` over one byte stream: host and adapter in two
processes with no ROS 2 in between. That is the shape of the
full-controller HIL — the simulated robot on the user's computer, the
control host on the board — and of a gateway that relays bytes without
reading them, as the BotLab device gateway does.

A message travels as its length — four bytes, big-endian — then UTF-8 JSON
naming its topic and carrying its text unchanged. The envelope is the
wire's; the text is :mod:`omo.transport`'s, so no sample is written by two
rules.

That is OMO's own wire. The BotLab page speaks another, OMOB v1
(:mod:`omo.wire.omob`), and nothing else: a link reads which of the two the
peer speaks in the peer's first four bytes and keeps to it for that peer. On
either, a publisher publishes and a subscriber is called with the same
topics and, for the control plane, the same text; the data plane of the
page's wire arrives as the contract's own objects.

Who reaches whom: :meth:`WireBus.listen` waits for the peer,
:meth:`WireBus.dial` goes to it and :meth:`WireBus.attach` takes a stream
somebody else already made — a socket pair, a WebSocket. A bus that listens
gets the next peer after one is gone; a bus that reached its peer itself
has no next one. A peer that connects is told what this side last published
about itself (:data:`ON_CONNECT`) before anything else.
"""

from __future__ import annotations

import json
import socket
import struct
import threading
import time
from collections import deque
from collections.abc import Callable
from json.encoder import encode_basestring_ascii as _quote

from botlab.hil.protocol import MAX_FRAME_BYTES

from .._errors import OmoError
from ..bus import INFO, STATE
from .omob import OmobLink, load, missing, speaks_omob
from .ws import _quickack

_LENGTH = struct.Struct("!I")
_decode_json = json.JSONDecoder().decode
#: Maximum JSON envelope size. The gateway also counts our length prefix.
MAX_FRAME = MAX_FRAME_BYTES - _LENGTH.size

#: What a peer is told first, when this side published on these topics: what
#: the adapter is, and where it is now. So a host that joins late — or one
#: that connects after the adapter was built — does not wait a period for
#: either. No command is repeated: a frame is for the adapter meant to take
#: it, not for the next one.
ON_CONNECT = (INFO, STATE)

_CHUNK = 65536
#: Small frames of one publication leave as one message. Beyond this a copy costs more.
_JOINED = 65536


def _coalesce_frames(frames: list[bytes]) -> list[bytes]:
    """Join adjacent small frames up to ``_JOINED`` without copying oversized frames."""
    if len(frames) <= 1:
        return frames
    out: list[bytes] = []
    batch: list[bytes] = []
    size = 0
    for frame in frames:
        length = len(frame)
        if length > _JOINED:
            if batch:
                out.append(batch[0] if len(batch) == 1 else b"".join(batch))
                batch.clear()
                size = 0
            out.append(frame)
            continue
        if size + length > _JOINED:
            out.append(batch[0] if len(batch) == 1 else b"".join(batch))
            batch.clear()
            size = 0
        batch.append(frame)
        size += length
    if batch:
        out.append(batch[0] if len(batch) == 1 else b"".join(batch))
    return out
#: How long :meth:`WireBus.spin_forever` spins at a time.
_SLICE = 0.1
_CLOSED = "this bus is closed"
#: A read, or an accept, that ran out of time.
_IDLE = (TimeoutError, socket.timeout, BlockingIOError)


class FrameTooLarge(OmoError):
    """A wire message exceeds the gateway's WebSocket payload limit."""


def _check_length(length: int) -> None:
    if length > MAX_FRAME:
        raise FrameTooLarge(
            f"wire frame of {length + _LENGTH.size} bytes exceeds the "
            f"{MAX_FRAME + _LENGTH.size} byte limit including the length prefix"
        )


def encode(topic: str, text: str, *, keep: bool = False) -> bytes:
    """One message as it travels."""
    # Same spelling as json.dumps and BotLab's encodeOmoWire, without making
    # an intermediate dictionary and visiting its three constant keys.
    if type(topic) is str and type(text) is str:
        flag = "true" if keep else "false"
        body = f'{{"topic": {_quote(topic)}, "text": {_quote(text)}, "keep": {flag}}}'
    else:
        body = json.dumps({"topic": topic, "text": text, "keep": bool(keep)}, ensure_ascii=True)
    _check_length(len(body))  # ASCII escapes make character and byte counts identical.
    return _LENGTH.pack(len(body)) + body.encode("ascii")


def decode(buffer: bytearray) -> tuple[str, str, bool] | None:
    """Take the first whole message off ``buffer`` — its topic, its text and
    whether it was kept — or ``None`` when no whole one is there yet.
    :class:`OmoError` when what is there is not one."""
    if len(buffer) < _LENGTH.size:
        return None
    (length,) = _LENGTH.unpack_from(buffer)
    _check_length(length)
    if len(buffer) < _LENGTH.size + length:
        return None
    body = buffer[_LENGTH.size : _LENGTH.size + length]
    del buffer[: _LENGTH.size + length]
    try:
        # The ordinary prefix rules out a BOM and UTF-16/32. Keep loads'
        # encoding detection for any other input.
        envelope = (_decode_json(body.decode("utf-8", "surrogatepass"))
                    if body.startswith(b'{"') else json.loads(body))
        topic, text, keep = envelope["topic"], envelope["text"], envelope["keep"]
        if not (
            isinstance(topic, str) and topic and isinstance(text, str) and isinstance(keep, bool)
        ):
            raise TypeError
    except (UnicodeDecodeError, ValueError, TypeError, KeyError) as error:
        raise OmoError("what came from the peer is not a message") from error
    return topic, text, keep


class WireBus:
    """``listen`` waits for the peer, ``dial`` goes to it, ``attach`` takes a
    stream somebody else made. With the peer gone nothing arrives, nothing
    goes out and no timer runs; a spin still takes the time asked of it, so
    a wait measured on this bus ends in its own time — as a wait on ROS 2
    does when the adapter's process is gone. ``publish`` may be called from
    any thread; ``spin`` from one."""

    def __init__(self, *, page_wire: bool = False) -> None:
        self._lock = threading.Lock()  # one writer at a time, from whichever thread
        self._stream = None
        self.connection = 0  # distinct even when a browser reconnects immediately
        self._listener: socket.socket | None = None
        self._sent: dict[str, list[bytes]] = {}  # the last message of each ON_CONNECT topic
        self._latest: dict[str, str] = {}  # the last kept message of a topic, sent or received
        self._subscribers: dict[str, list[Callable[..., None]]] = {}
        # (topic, text, kept, published here), not yet handed over. The text is the JSON wire's
        # document, or — on the page's wire — the data plane's decoded object.
        self._frames: deque[tuple] = deque()
        self._buffer = bytearray()  # read, not yet a whole message
        self._timers: list[list] = []  # [period, callback, due]
        self._closed = False
        self._gone: str | None = None  # why there is no peer and will be none
        #: Whether this side speaks BotLab's wire before it heard the peer. The BotLab page always
        #: speaks first, so a bus that serves one needs no such thing: it is how OMO plays the page.
        self._speaks_page_wire = page_wire
        # The peer's wire: BotLab's (omo.wire.omob.OmobLink) once the peer spoke it, or the JSON envelope.
        self._realtime = False
        self._link = self._page_link() if page_wire else None

    def set_realtime(self, enabled: bool) -> None:
        """Whether this side's BotLab link parses STATES lazily. Kept across
        reconnect, where the next link is built with the same setting."""
        self._realtime = bool(enabled)
        if self._link is not None:
            self._link.set_realtime(self._realtime)

    @property
    def now(self) -> float:
        return time.monotonic()

    @property
    def port(self) -> int:
        """The port a listening bus waits on."""
        return self._listener.getsockname()[1]

    @property
    def connected(self) -> bool:
        return self._stream is not None

    @property
    def stream(self):
        """The stream the page is read on and written to; ``None`` without a page."""
        return self._stream

    @property
    def binary(self) -> bool:
        """Whether the page speaks BotLab's wire, not the JSON envelope."""
        return self._link is not None

    def export_codec(self) -> dict | None:
        """The OMOB codec's state for this page — the sensor samples it keeps
        for the generation, the declared parameters — or ``None`` while the
        page speaks the JSON envelope."""
        return None if self._link is None else self._link.export()

    def frames(self, topic: str, text, *, keep: bool = False) -> list[bytes]:
        """The frames that carry one publication on the page's wire — what
        :meth:`publish` would write, for somewhere else to write."""
        return self._encode(topic, text, keep)

    def seed_codec(self, record) -> None:
        """Read the page's OMOB frames on from where another process left
        off (see :meth:`export_codec`). ``None`` leaves the wire to be told
        by the page's first frame, as ever."""
        if record is not None:
            self._link = self._page_link()
            self._link.restore(record)

    def is_current(self, connection: int) -> bool:
        """Queued work belongs to one live peer, including its gateway lease."""
        stream = self._stream
        if stream is None or self.connection != connection:
            return False
        try:
            if check := getattr(stream, "check_lease", None):
                check()
        except OSError:
            return False
        return self._stream is stream

    def paired_browser(self, connection: int) -> bool:
        """A grant belongs to one SSH-authorized or encrypted board session."""
        stream = self._stream
        return (getattr(stream, "grant", None) is not None and self.is_current(connection)
                and self._stream is stream)

    @property
    def gone(self) -> str | None:
        """Why this bus has no peer and will have none; ``None`` while that
        is not so."""
        return self._gone

    # -- reaching the peer ---------------------------------------------------

    def listen(self, host: str, port: int) -> None:
        """Wait for a peer on ``host:port`` — inside ``spin``, so a wait on
        this bus is what accepts it. ``port`` 0 leaves the choice to the
        system; :attr:`port` then tells which."""
        self._require_free()
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((host, port))
            listener.listen(1)
        except OSError as error:
            listener.close()
            raise OmoError(f"cannot listen on {host}:{port}: {error}") from error
        self._listener = listener

    def dial(self, host: str, port: int, *, timeout: float = 5.0) -> None:
        """Go to the peer on ``host:port``."""
        self._require_free()
        try:
            stream = socket.create_connection((host, port), timeout=timeout)
        except OSError as error:
            raise OmoError(f"cannot reach {host}:{port}: {error}") from error
        _unlag(stream)
        self._connected(stream)

    def attach(self, stream) -> None:
        """Take a stream somebody else already made: a socket pair, a
        WebSocket. It is used as a socket is — ``recv``, ``sendall``,
        ``settimeout``, ``close``."""
        self._require_free()
        self._connected(stream)

    def serve_peer(self, stream) -> None:
        """Handle one already paired page on its connection thread.

        The gateway serializes leases. Keep the service's subscriptions
        between pages, but never carry partial or queued input across leases.
        This side has no timers: the controller owns its own clock.
        """
        self.attach(stream)
        try:
            while self.connected:
                if self._read(stream, None):
                    while self._frames:
                        stream.check_lease()
                        self._hand_over()
        finally:
            with self._lock:
                self._drop("page disconnected")
                self._gone = None

    def serve_sensor_peer(self, stream) -> None:
        """Dedicated inbound lane for OMO_SENSOR camera frames so large images
        never head-of-line block 200 Hz STATE/COMMAND or interactive terminal frames."""
        buf = bytearray()
        try:
            while not self._closed:
                try:
                    stream.settimeout(None)
                    chunk = stream.recv(_CHUNK)
                except _IDLE:
                    continue
                except OSError:
                    return
                if not chunk:
                    return
                link = self._link
                if link is None:
                    with self._lock:
                        if self._link is None:
                            self._link = self._page_link()
                        link = self._link
                data = bytes(buf) + chunk if buf else chunk
                buf.clear()
                try:
                    rest = link.receive_sensor(data)
                except OmoError:
                    return
                if rest:
                    buf += rest
        finally:
            _shut(stream)

    def close(self) -> None:
        """End this bus, from whichever thread. A spin in progress ends
        quietly; a later one is an error."""
        with self._lock:
            self._closed = True
            stream, self._stream = self._stream, None
            listener, self._listener = self._listener, None
            self._frames.clear()
        for end in (listener, stream):
            if end is not None:
                _shut(end)

    def _require_free(self) -> None:
        if self._closed:
            raise OmoError(_CLOSED)
        if self._listener is not None or self._stream is not None or self._gone is not None:
            raise OmoError("this bus already listens, or has, or had, a peer")

    def _connected(self, stream) -> None:
        with self._lock:
            if self._closed:
                _shut(stream)
                return
            self.connection += 1
            self._stream = stream
            self._link = self._page_link() if self._speaks_page_wire else None  # each peer says which wire it speaks
            for topic in ON_CONNECT:
                for frame in self._sent.get(topic, ()):
                    self._write(frame)

    # -- the bus -------------------------------------------------------------

    def publish(
        self, topic: str, text, *, keep: bool = False, expected_connection: int | None = None
    ) -> None:
        frames = self._encode(topic, text, keep)
        with self._lock:
            # Encoding a large reply can span a reconnect. Never send it to
            # the next page, even if that page has reused the same request ID.
            if expected_connection is not None and not self.is_current(expected_connection):
                return
            if topic in ON_CONNECT or keep:
                self._sent[topic] = frames
            if keep:
                self._latest[topic] = text
            if self._subscribers.get(topic):
                self._frames.append((topic, text, keep, True))  # told here too, in a spin
            if self._stream is not None:
                # Coalesce adjacent small frames (e.g. command + telemetry) into one record:
                # each message costs an encryption and a system call.
                for chunk in _coalesce_frames(frames):
                    self._write(chunk)

    @property
    def takes_frames(self) -> bool:
        """Whether the peer spoke OMOB: a JSON peer cannot read a frame."""
        return self._link is not None

    def publish_frame(self, frame: bytes, *, expected_connection: int) -> None:
        """A frame already laid out for the page that asked for it on this connection."""
        with self._lock:
            if self.is_current(expected_connection) and self._stream is not None:
                self._write(frame)

    def _encode(self, topic: str, text, keep: bool) -> list[bytes]:
        """The frames that carry one publication on the peer's wire. On the
        JSON envelope the message is its text, as it always was; on BotLab's
        a state is more than one frame (:mod:`omo.wire.omob`)."""
        link = self._link
        if link is None:
            return [encode(topic, text, keep=keep)]
        return link.encode(topic, text, keep=keep)

    def subscribe(
        self, topic: str, callback: Callable[[str], None], *, keep: bool = False
    ) -> None:
        self._subscribers.setdefault(topic, []).append(callback)
        if keep and topic in self._latest:
            callback(self._latest[topic])

    def every(self, period: float, callback: Callable[[], None]) -> None:
        if not period > 0:
            raise ValueError(f"the period must be positive, not {period!r}")
        self._timers.append([period, callback, self.now + period])

    def spin(self, seconds: float) -> None:
        """Hand over one message that arrived, or run one timer that is due,
        within ``seconds`` — whichever comes first."""
        if not seconds > 0:
            raise ValueError(f"seconds must be positive, not {seconds!r}")
        if self._closed:
            raise OmoError(_CLOSED)
        limit = self.now + seconds
        while True:
            if self._hand_over():
                return
            if self._closed:
                return  # closed from another thread under this spin
            if self._gone is not None:
                break
            wait = limit - self.now
            due = min((timer[2] for timer in self._timers), default=None)
            if due is not None:
                if due <= self.now:
                    self._fire()
                    return
                wait = min(wait, due - self.now)
            if wait <= 0:
                return
            stream = self._stream
            if stream is None:
                if self._accept(wait):
                    continue
            elif self._read(stream, wait):
                continue
        time.sleep(max(0.0, limit - self.now))  # nobody is there: the wait is still waited

    def spin_forever(self) -> None:
        """Until the bus is closed or — reached, not listening — until the
        peer is gone."""
        while not self._closed and self._gone is None:
            try:
                self.spin(_SLICE)
            except OmoError:
                if not self._closed:
                    raise
                return

    # -- internals ----------------------------------------------------------

    def _accept(self, wait: float) -> bool:
        listener = self._listener
        if listener is None or self._closed:
            return False
        try:
            listener.settimeout(wait)
            stream, _ = listener.accept()
        except _IDLE:
            return False
        except OSError as error:
            if self._closed or self._listener is not listener:
                return False
            raise OmoError(f"cannot accept a peer: {error}") from error
        if self._closed or self._listener is not listener:
            _shut(stream)
            return False
        _unlag(stream)
        self._connected(stream)
        return True

    def _read(self, stream, wait: float | None) -> bool:
        """Read what the peer sent into messages waiting to be handed over."""
        try:
            stream.settimeout(wait)
            chunk = stream.recv(_CHUNK)
        except _IDLE:
            return False
        except OSError as error:
            self._lost(f"the link failed: {error}")
            return False
        if not chunk:
            self._lost("the peer closed the connection")
            return False
        link = self._link
        data = chunk
        if link is None:
            self._buffer += chunk
            if speaks_omob(self._buffer):
                link = self._link = self._page_link()
                data = bytes(self._buffer)  # the buffer is the JSON wire's: the page's wire reads the record as it is
                self._buffer.clear()
        try:
            if link is None:
                while (frame := decode(self._buffer)) is not None:
                    self._frames.append((*frame, False))
            else:
                if self._buffer:  # the start of a frame came with the read before
                    data = bytes(self._buffer) + data
                    self._buffer.clear()
                arrived = []
                self._buffer += link.receive(data, arrived)  # what is not a whole frame yet
                self._frames.extend((*message, False) for message in arrived)
        except OmoError as error:
            self._lost(str(error))
        return True

    def _page_link(self) -> OmobLink:
        """The link to a peer on BotLab's wire, or why there is none on this interpreter."""
        frames = load()
        if frames is None:
            raise OmoError(f"the peer speaks OMOB v1 and its codec cannot be loaded: {missing()}")
        link = OmobLink(frames)
        link.set_realtime(self._realtime)
        return link

    def _lost(self, why: str) -> None:
        with self._lock:
            self._drop(why)

    def _drop(self, why: str) -> None:
        """The peer is gone (the lock is held). What it sent and was not yet
        handed over went with it — nothing half a link carried is trusted —
        while what this side published stays to be told here. A bus that
        listens is free to take its next peer; any other has no next one,
        and :attr:`gone` says why."""
        stream, self._stream = self._stream, None
        self._frames = deque(frame for frame in self._frames if frame[3])
        self._buffer.clear()
        if stream is None:
            return
        if self._listener is None:
            self._gone = f"the peer is gone: {why}"
        _shut(stream)

    def _write(self, frame: bytes) -> None:
        try:
            self._stream.sendall(frame)
        except OSError as error:
            self._drop(f"the link failed: {error}")

    def _hand_over(self) -> bool:
        """Call the subscribers of the first message read and not yet handed
        over — one message per spin, as on ROS 2."""
        while self._frames:
            topic, text, keep, _ = self._frames.popleft()
            if keep:
                self._latest[topic] = text
            callbacks = self._subscribers.get(topic)
            if callbacks:
                for callback in callbacks:
                    callback(text)
                return True
        return False

    def _fire(self) -> None:
        timer = min(self._timers, key=lambda item: item[2])
        # One that fired late keeps its phase when it still can; one that lost
        # more than a period does not catch up.
        following = timer[2] + timer[0]
        timer[2] = following if following > self.now else self.now + timer[0]
        timer[1]()


def _unlag(stream) -> None:
    """Send each message as soon as it is written, and acknowledge what is read as soon as it
    came. Nagle's algorithm holds the second of two small writes until the first is
    acknowledged — and a peer that only reads, waiting for that second one, has nothing to
    acknowledge it with. A receipt must not trail the state before it."""
    try:
        stream.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
        pass  # not TCP: nothing is held back there
    _quickack(stream)


def _shut(stream) -> None:
    """End a stream from whichever thread. ``shutdown`` comes first: it wakes
    a read that waits on the stream in the thread that spins."""
    if shutdown := getattr(stream, "shutdown", None):
        try:
            shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
    try:
        stream.close()
    except OSError:
        pass
