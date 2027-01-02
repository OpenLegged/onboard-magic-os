"""WebSocket on a socket OMO owns, for the paired device's two listeners.

The paired service hands a run's page link over to the controller process —
the socket, with the records' counters — and takes it back when the run ends.
``websockets`` reads a connection's socket from a thread of its own for as
long as the connection lives (17.x), or from whoever calls ``recv`` (13.1),
so a socket it holds cannot change hands. Here the handler thread is the only
reader and :meth:`Connection.detach` leaves the socket at a frame boundary,
with whatever was read and not yet framed beside it. Only what the paired
listeners need is here: the opening handshake, binary and text messages,
ping/pong keepalive and the closing handshake of RFC 6455 — no extensions and
no subprotocols are ever negotiated.

:class:`Connection` offers what ``websockets``' synchronous connection does
where the gateways touch it — ``recv(timeout)``, ``send``, ``close(code,
reason)``, ``request`` and ``socket`` — so botlab-python's ``Gateway`` and
``omo.board_channel`` run over it unchanged. :func:`serve` returns a server
shaped as botlab-python's ``_LocalServer`` binds one.
"""

from __future__ import annotations

import base64
import binascii
import hashlib
import re
import select
import selectors
import socket
import struct
import threading
import time
import traceback

import numpy as np

__all__ = ["CLOSE", "Closed", "Connection", "PING", "PONG", "Protocol", "Request", "serve"]

GUID = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
CONTINUATION, TEXT, BINARY = 0x0, 0x1, 0x2
CLOSE, PING, PONG = 0x8, 0x9, 0xA
#: What a reader refuses a frame for, and the status it closes with.
NORMAL, PROTOCOL_ERROR, POLICY, TOO_BIG = 1000, 1002, 1008, 1009
#: The request head a listener reads at most, and how long it waits for it.
MAX_REQUEST = 16 * 1024
OPEN_TIMEOUT = 5.0
#: How long a blocking read waits before it looks at the keepalive, how long
#: a closing side waits for the peer's Close, and how long one write may take.
_SLICE = 1.0
_CLOSE_TIMEOUT = 1.0
_WRITE_TIMEOUT = 30.0
#: A ping goes out after this many seconds without a frame, and the link
#: ends when no Pong follows within the second many more.
KEEPALIVE = (20.0, 20.0)
#: Linux only. The acknowledgment of what was read goes out at once instead of in the
#: kernel's delayed ACK, which waits up to 40 ms for something to piggyback on.
_QUICKACK = getattr(socket, "TCP_QUICKACK", None)
_OPEN, _CLOSING, _CLOSED, _DETACHED = "open", "closing", "closed", "detached"
_TOKEN = re.compile(r"[!#$%&'*+\-.^_`|~0-9A-Za-z]+")
_HEAD_END = re.compile(rb"\r?\n\r?\n")


class Closed(OSError):
    """The peer's Close frame, or the connection's end without one.

    ``code`` is the status the peer sent, or ``None`` when the socket ended
    without a Close frame — a reset, an EOF, a timeout, our own shutdown."""

    def __init__(self, code: int | None, reason: str = "") -> None:
        head = f"websocket close {code}" if code is not None else "websocket closed"
        super().__init__(f"{head}{': ' + reason if reason else ''}")
        self.code = code
        self.reason = reason


class Protocol(OSError):
    """What came is not a frame a server may read. ``code`` closes the link."""

    def __init__(self, detail: str, code: int = PROTOCOL_ERROR) -> None:
        super().__init__(f"[omo] {detail}")
        self.code = code


class _Headers:
    """The request's headers: names without case, every value in order."""

    def __init__(self, pairs: list[tuple[str, str]]) -> None:
        self._pairs = [(name.lower(), value.strip()) for name, value in pairs]

    def get_all(self, name: str) -> list[str]:
        name = name.lower()
        return [value for key, value in self._pairs if key == name]

    def get(self, name: str, default=None):
        values = self.get_all(name)
        return values[0] if values else default

    def __contains__(self, name: str) -> bool:
        return bool(self.get_all(name))


class Request:
    """The opening handshake's request: its target and its headers."""

    def __init__(self, target: str, headers: list[tuple[str, str]]) -> None:
        self.path = target
        self.headers = _Headers(headers)


class _Refused(Exception):
    """The handshake is answered with an HTTP status instead."""

    def __init__(self, status: int, reason: str, extra: str = "") -> None:
        super().__init__(f"HTTP {status} {reason}")
        self.status, self.reason, self.extra = status, reason, extra


# -- frames ---------------------------------------------------------------------


def _unmask_in_place(payload: memoryview, key: bytes) -> None:
    """A client's payload unmasked where it lies in the framer's buffer, a
    writable view: whole 32-bit words at a time — the key is four bytes, so
    every word of the payload meets the same four key bytes — and a tail of
    fewer than four bytes one byte at a time."""
    size = len(payload)
    words, tail = divmod(size, 4)
    if words:
        body = np.frombuffer(payload, "<u4", words)
        body ^= int.from_bytes(key, "little")
    for index in range(size - tail, size):
        payload[index] ^= key[index & 3]


def _unmask(payload: bytes, key: bytes) -> bytes:
    """A client's payload as it wrote it before masking."""
    out = bytearray(payload)
    _unmask_in_place(memoryview(out), key)
    return bytes(out)


def _frame(buffer: bytearray, max_size: int):
    """The first frame in ``buffer`` — ``(fin, opcode, payload)``, cut off the
    buffer — or ``None`` while no whole one is there. :class:`Protocol` for
    what RFC 6455 has a server refuse: a reserved bit, an undefined opcode, a
    control frame that is long or fragmented, a client's frame that is not
    masked, a length not written in its fewest bytes, a frame past the limit."""
    if len(buffer) < 2:
        return None
    first, second = buffer[0], buffer[1]
    fin, rsv, opcode = first & 0x80, first & 0x70, first & 0x0F
    masked, length = second & 0x80, second & 0x7F
    if rsv:
        raise Protocol("a frame sets a reserved bit and no extension was negotiated")
    if opcode not in (CONTINUATION, TEXT, BINARY, CLOSE, PING, PONG):
        raise Protocol(f"a frame of opcode 0x{opcode:02x} is not defined")
    if opcode in (CLOSE, PING, PONG) and (not fin or length > 125):
        raise Protocol("a control frame that is fragmented or longer than 125 bytes")
    if not masked:
        raise Protocol("a frame from the client that is not masked")
    at = 2
    if length == 126:
        if len(buffer) < 4:
            return None
        length = struct.unpack_from("!H", buffer, 2)[0]
        at = 4
        if length < 126:
            raise Protocol("a frame length written in two bytes where one would do")
    elif length == 127:
        if len(buffer) < 10:
            return None
        length = struct.unpack_from("!Q", buffer, 2)[0]
        at = 10
        if length < 65536 or length >= 2 ** 63:
            raise Protocol("a frame length written in eight bytes where fewer would do")
    if length > max_size:
        raise Protocol(f"a frame of {length} bytes is past the {max_size} byte limit", TOO_BIG)
    if len(buffer) < at + 4:
        return None
    key = bytes(buffer[at:at + 4])
    at += 4
    end = at + length
    if len(buffer) < end:
        return None
    payload = _unmasked(buffer, at, end, key) if length else b""
    del buffer[:end]
    return fin, opcode, payload


def _unmasked(buffer: bytearray, at: int, end: int, key: bytes) -> bytes:
    """The frame's payload out of ``buffer``, unmasked where it lies first: no
    view of the buffer outlives the call, so the caller may cut the frame off."""
    payload = memoryview(buffer)[at:end]
    _unmask_in_place(payload, key)
    return bytes(payload)


def _head(length: int, opcode: int) -> bytes:
    """A server's frame head: FIN, the opcode, and the length in its fewest bytes."""
    if length < 126:
        return bytes((0x80 | opcode, length))
    if length < 65536:
        return bytes((0x80 | opcode, 126)) + struct.pack("!H", length)
    return bytes((0x80 | opcode, 127)) + struct.pack("!Q", length)


def _close_payload(code: int | None, reason: str) -> bytes:
    if code is None:
        return b""
    text = reason.encode("utf-8")[:123]
    while text and text[-1] & 0xC0 == 0x80:  # never cut a character in half
        text = text[:-1]
    return struct.pack("!H", code) + text


def _close_code(payload: bytes) -> tuple[int | None, str]:
    """What a Close frame says: nothing, or a code and a reason."""
    if not payload:
        return None, ""
    if len(payload) == 1:
        raise Protocol("a Close frame of one byte")
    code = struct.unpack_from("!H", payload)[0]
    try:
        return code, payload[2:].decode("utf-8")
    except UnicodeDecodeError as error:
        raise Protocol("a Close frame whose reason is not UTF-8") from error


def _quickack(sock) -> None:
    """Ask for the acknowledgment of what came at once. Linux grants it for the moment only and
    clears it as the connection goes, so it is asked again after every read: in a 200 Hz
    request-response loop a peer left waiting on a delayed ACK is held for up to 40 ms a beat."""
    if _QUICKACK is None:
        return
    try:
        sock.setsockopt(socket.IPPROTO_TCP, _QUICKACK, 1)
    except OSError:
        pass  # not TCP: nothing is delayed there


class Framer:
    """Frames in and out of one TCP socket. One reader at a time; the writes
    are serialized. The socket never blocks: a read takes what is there and
    waits with ``poll``; a write that cannot go at once waits to be asked for
    more. The socket's own timeout is not used, so a reader never waits on a
    writer's deadline."""

    def __init__(self, sock: socket.socket, max_size: int) -> None:
        self.socket = sock
        self.max_size = max_size
        self.buffer = bytearray()  # read, not yet a whole frame
        sock.setblocking(False)
        self._selector = selectors.PollSelector()
        self._selector.register(sock, selectors.EVENT_READ)
        self._writing = threading.Lock()
        self._parts: list[bytes] | None = None  # a data message arriving in fragments
        self._size = 0
        self.on_pong = lambda: None
        self.on_close = lambda payload: Closed(*_close_code(payload))

    def release(self) -> None:
        """Stop watching the socket: it is closed, or it changes hands."""
        try:
            self._selector.unregister(self.socket)
        except (KeyError, ValueError, OSError):
            pass
        self._selector.close()

    def fill(self, timeout: float | None) -> None:
        """Read what is there into the buffer within ``timeout``; ``TimeoutError``
        when nothing came. A part that came is kept for the next read. What is
        there is taken without a wait first: a reader told the socket is ready
        pays one read, not a poll for every layer that waited on it."""
        limit = None if timeout is None else time.monotonic() + timeout
        while True:
            try:
                chunk = self.socket.recv(65536)
            except BlockingIOError:
                left = None if limit is None else max(0.0, limit - time.monotonic())
                if not self._selector.select(left):
                    raise TimeoutError from None
            except OSError as error:
                raise Closed(None, f"the link failed: {error}") from error
            else:
                if not chunk:
                    raise Closed(None, "the peer closed the connection")
                _quickack(self.socket)
                self.buffer += chunk
                return

    def read(self, timeout: float | None) -> tuple[int, bytes]:
        """The next data message — ``(TEXT or BINARY, payload)``, whole. Ping,
        Pong and Close are answered here; a Close raises :class:`Closed`.
        ``TimeoutError`` when nothing whole came within ``timeout``."""
        while True:
            frame = _frame(self.buffer, self.max_size)
            if frame is None:
                self.fill(timeout)
                continue
            fin, opcode, payload = frame
            if opcode == PING:
                self.write(PONG, payload)
                continue
            if opcode == PONG:
                self.on_pong()
                continue
            if opcode == CLOSE:
                raise self.on_close(payload)
            if opcode == CONTINUATION:
                if self._parts is None:
                    raise Protocol("a continuation frame that continues nothing")
                self._parts.append(payload)
                self._size += len(payload)
                self._check(self._size)
                if not fin:
                    continue
                opcode, payload = self._opcode, b"".join(self._parts)
                self._parts, self._size = None, 0
            elif self._parts is not None:
                raise Protocol("a data frame inside a fragmented message")
            elif not fin:
                self._parts, self._opcode, self._size = [payload], opcode, len(payload)
                continue
            return opcode, payload

    def _check(self, size: int) -> None:
        if size > self.max_size:
            raise Protocol(f"a message of {size} bytes is past the {self.max_size} byte limit", TOO_BIG)

    def write(self, opcode: int, payload: bytes) -> None:
        head = _head(len(payload), opcode)
        with self._writing:
            # Small frames coalesce into one send() syscall; large frames avoid copying the whole payload.
            if len(payload) <= 65536:
                self._send(head + payload)
            else:
                self._send(head)
                self._send(payload)

    def send(self, data: bytes) -> None:
        """Raw bytes, as the handshake's answer: not a frame."""
        self._send(data)

    def _send(self, data: bytes) -> None:
        """Bytes out, whole. A write that cannot go at once waits to be asked
        for more, for at most ``_WRITE_TIMEOUT`` in all."""
        limit = None  # set when a write first cannot go at once
        view = memoryview(data)
        while view:
            try:
                count = self.socket.send(view)
            except BlockingIOError:
                count = 0
            except OSError as error:
                raise Closed(None, f"the link failed: {error}") from error
            if count:
                view = view[count:]
                continue
            if limit is None:
                limit = time.monotonic() + _WRITE_TIMEOUT
            try:
                waiter = select.poll()  # any descriptor number, which select() does not take
                waiter.register(self.socket, select.POLLOUT)
                writable = waiter.poll(max(0.0, limit - time.monotonic()) * 1000)
            except (OSError, ValueError) as error:  # ValueError: closed under this writer
                raise Closed(None, f"the link failed: {error}") from error
            if not writable:
                raise Closed(None, "the link failed: timed out") from None


# -- one connection -------------------------------------------------------------


class Connection:
    """One WebSocket the listener accepted, or took back from another process.

    ``recv`` hands over one message at a time — ``bytes`` or ``str`` — and
    raises ``TimeoutError`` when none came in time; :class:`Closed` (an
    ``OSError``) ends it. While it waits it keeps the link alive: a ping goes
    out after ``keepalive[0]`` seconds without a frame, and the link ends when
    no pong follows within ``keepalive[1]`` more.
    """

    def __init__(self, sock: socket.socket, request: Request | None, max_size: int, *,
                 keepalive: tuple[float, float] = KEEPALIVE, framer: Framer | None = None) -> None:
        self.socket = sock
        self.request = request
        self.max_size = max_size
        self.keepalive = keepalive
        self._framer = framer if framer is not None else Framer(sock, max_size)
        self._framer.on_pong = self._heard
        self._framer.on_close = self._peer_closed
        self._state = _OPEN
        self._received = time.monotonic()
        self._ping: float | None = None
        self._closing_at = 0.0
        self._lock = threading.Lock()
        self.close_code: int | None = None
        self.close_reason = ""

    @property
    def state(self) -> str:
        return self._state

    @property
    def closed(self) -> bool:
        """Whether nothing more can be written from here."""
        return self._state != _OPEN

    @property
    def detached(self) -> bool:
        """Whether the socket was handed to another process, and is not this side's anymore."""
        return self._state == _DETACHED

    @property
    def pending(self) -> bool:
        """Whether a frame's bytes were read with the frame before them and
        wait in the buffer — not on the socket, where a selector would say so."""
        return bool(self._framer.buffer)

    # -- reading ---------------------------------------------------------------

    def recv(self, timeout: float | None = None):
        """The next message: ``bytes`` for a binary one, ``str`` for a text
        one. ``None`` waits as long as it takes; a number waits that long and
        raises ``TimeoutError``."""
        limit = None if timeout is None else time.monotonic() + max(0.0, timeout)
        while True:
            if self._state == _DETACHED:
                raise Closed(None, "the link was handed to another process")
            if self._state == _CLOSING and time.monotonic() - self._closing_at > _CLOSE_TIMEOUT:
                raise Closed(None, "the peer did not answer the Close")
            left = _SLICE if limit is None else limit - time.monotonic()
            try:
                opcode, payload = self._framer.read(max(0.0, min(_SLICE, left)))
                break
            except TimeoutError:
                if limit is not None and time.monotonic() >= limit:
                    raise
                self._keepalive()
            except Protocol as error:
                raise self.refuse(str(error), error.code) from error
        self._heard()
        if opcode == TEXT:
            try:
                return payload.decode("utf-8")
            except UnicodeDecodeError as error:
                raise self.refuse("a text frame that is not UTF-8", 1007) from error
        return payload

    def _keepalive(self) -> None:
        interval, answer = self.keepalive
        if self._ping is None:
            if time.monotonic() - self._received < interval:
                return
            self._framer.write(PING, b"omo")
            self._ping = time.monotonic()
        elif time.monotonic() - self._ping > answer:
            self.close(1011, "keepalive ping timeout")
            raise Closed(None, "keepalive ping timeout")

    def _heard(self) -> None:
        self._ping = None
        self._received = time.monotonic()

    def _peer_closed(self, payload: bytes) -> Closed:
        """The peer's Close: echoed unless ours is already out, and the link ended."""
        code, reason = _close_code(payload)
        with self._lock:
            echo = self._state == _OPEN
            if self._state in (_OPEN, _CLOSING):
                self.close_code, self.close_reason = code, reason
                self._state = _CLOSED
        if echo:
            try:
                self._framer.write(CLOSE, _close_payload(code, reason))
            except Closed:
                pass
        return Closed(code, reason)

    def refuse(self, detail: str, code: int) -> Closed:
        """End the link for what the peer sent: the Close says why."""
        self.close(code, detail)
        return Closed(None, detail)

    # -- writing ---------------------------------------------------------------

    def send(self, data) -> None:
        """One message: ``str`` as a text frame, anything else as binary."""
        if isinstance(data, str):
            opcode, payload = TEXT, data.encode("utf-8")
        else:
            opcode, payload = BINARY, bytes(data)
        if len(payload) > self.max_size:
            raise Protocol(f"a message of {len(payload)} bytes is past the {self.max_size} byte limit", TOO_BIG)
        if self.closed:
            raise Closed(self.close_code, self.close_reason)
        self._framer.write(opcode, payload)

    def close(self, code: int = NORMAL, reason: str = "") -> None:
        """Send a Close. The peer's answer is read by whoever reads next; the
        socket is closed when the handler is done (:meth:`finish`)."""
        with self._lock:
            if self._state != _OPEN:
                return
            self._state, self._closing_at = _CLOSING, time.monotonic()
        try:
            self._framer.write(CLOSE, _close_payload(code, reason))
        except Closed:
            self._state = _CLOSED

    def finish(self) -> None:
        """The handler is done: a Close goes out if none did, the peer's is
        awaited briefly, and the socket is closed — unless the socket changed
        hands, and is now whoever took it that closes it."""
        if self._state == _DETACHED:
            return
        if self._state == _OPEN:
            self.close(NORMAL, "")
        if self._state == _CLOSING:
            try:
                while True:
                    self._framer.read(_CLOSE_TIMEOUT)
            except (Closed, TimeoutError, Protocol, OSError):
                pass
        self._state = _CLOSED
        self._framer.release()
        for action in (lambda: self.socket.shutdown(socket.SHUT_RDWR), self.socket.close):
            try:
                action()
            except OSError:
                pass

    # -- changing hands ----------------------------------------------------------

    def detach(self) -> tuple[socket.socket, bytes]:
        """The socket for another process to read from here on: nothing of
        this side's stays on it. What was read and not yet framed goes with
        it, so the next reader starts where this one stopped."""
        with self._lock:
            if self._state != _OPEN:
                raise Closed(None, "the link is not open")
            self._state = _DETACHED
        pending = bytes(self._framer.buffer)
        self._framer.buffer.clear()
        self._framer.release()
        return self.socket, pending

    @classmethod
    def attached(cls, sock, pending: bytes, max_size: int, *,
                 keepalive: tuple[float, float] = KEEPALIVE) -> Connection:
        """The connection another process detached, taken up where it stopped.
        ``sock`` is the socket, or the descriptor another process left it at."""
        if isinstance(sock, int):
            sock = socket.socket(fileno=sock)
        connection = cls(sock, None, max_size, keepalive=keepalive)
        connection._framer.buffer += pending
        return connection


# -- the opening handshake -------------------------------------------------------


def _tokens(value: str) -> list[str]:
    return [token.strip().lower() for token in value.split(",")]


def _handshake(framer: Framer, timeout: float) -> Request:
    """Read the request head and answer it. ``_Refused`` says with what status
    instead; bytes past the head stay in the buffer for the frames to come."""
    while not (match := _HEAD_END.search(framer.buffer)):
        if len(framer.buffer) > MAX_REQUEST:
            raise _Refused(431, "Request Header Fields Too Large")
        framer.fill(timeout)
    head = bytes(framer.buffer[:match.start()])
    del framer.buffer[:match.end()]
    lines = head.decode("latin-1").replace("\r\n", "\n").split("\n")
    parts = lines[0].split()
    try:
        version = float(parts[2][5:]) if len(parts) == 3 and parts[2].startswith("HTTP/") else 0.0
    except ValueError:
        version = 0.0
    if len(parts) != 3 or parts[0] != "GET" or not version:
        raise _Refused(400, "Bad Request")
    if version < 1.1:
        raise _Refused(505, "HTTP Version Not Supported")
    headers: list[tuple[str, str]] = []
    for line in lines[1:]:
        name, colon, value = line.partition(":")
        if not colon or not _TOKEN.fullmatch(name):
            raise _Refused(400, "Bad Request")
        headers.append((name, value.strip()))
    request = Request(parts[1], headers)
    fields = request.headers
    key = fields.get_all("Sec-WebSocket-Key")
    if "websocket" not in _tokens(fields.get("Upgrade", "")):
        raise _Refused(426, "Upgrade Required")
    if "upgrade" not in _tokens(fields.get("Connection", "")) or "host" not in fields:
        raise _Refused(400, "Bad Request")
    if fields.get("Sec-WebSocket-Version") != "13":
        raise _Refused(426, "Upgrade Required", "Sec-WebSocket-Version: 13\r\n")
    try:
        valid = len(key) == 1 and len(base64.b64decode(key[0], validate=True)) == 16
    except (binascii.Error, ValueError):
        valid = False
    if not valid:
        raise _Refused(400, "Bad Request")
    accept = base64.b64encode(hashlib.sha1(key[0].encode("ascii") + GUID).digest()).decode("ascii")
    framer.send(
        "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {accept}\r\n\r\n".encode("ascii")
    )
    return request


def _answer(sock: socket.socket, refused: _Refused) -> None:
    try:
        sock.settimeout(_WRITE_TIMEOUT)
        sock.sendall(f"HTTP/1.1 {refused.status} {refused.reason}\r\nConnection: close\r\n"
                     f"{refused.extra}Content-Length: 0\r\n\r\n".encode("ascii"))
    except OSError:
        pass


# -- the server -----------------------------------------------------------------


class Server:
    """What :func:`serve` binds: a listener, a thread per connection, and a
    ``shutdown`` that closes them all with 1001 — as botlab-python's
    ``_LocalServer`` expects of the server it is given."""

    def __init__(self, handler, host: str, port: int, *, max_size: int,
                 open_timeout: float = OPEN_TIMEOUT, keepalive: tuple[float, float] = KEEPALIVE) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((host, port))
        self.socket.listen(128)
        self._handler = handler
        self._max_size = max_size
        self._open_timeout = open_timeout
        self._keepalive = keepalive
        self._lock = threading.Lock()
        self._connections: set[Connection] = set()
        self._threads: set[threading.Thread] = set()
        self._stopped = threading.Event()
        self._wake, self._tap = socket.socketpair()
        self._selector = selectors.PollSelector()
        self._selector.register(self.socket, selectors.EVENT_READ)
        self._selector.register(self._wake, selectors.EVENT_READ)

    def serve_forever(self) -> None:
        """Accept until ``shutdown``; each connection is served in its own thread."""
        while not self._stopped.is_set():
            try:
                ready = self._selector.select(0.5)
            except (OSError, ValueError):
                break
            for key, _ in ready:
                if key.fileobj is self._wake:
                    continue
                try:
                    sock, _ = self.socket.accept()
                except OSError:
                    if self._stopped.is_set():
                        break
                    raise
                thread = threading.Thread(target=self._serve, args=(sock,), name="omo-ws", daemon=True)
                with self._lock:
                    self._threads.add(thread)
                thread.start()
        with self._lock:
            threads = tuple(self._threads)
        for thread in threads:
            thread.join(5)

    def shutdown(self) -> None:
        """Stop accepting and close every connection with 1001. Idempotent."""
        with self._lock:
            if self._stopped.is_set():
                return
            self._stopped.set()
            connections = tuple(self._connections)
        for connection in connections:
            connection.close(1001, "gateway stopping")
        try:
            self.socket.close()
        except OSError:
            pass
        try:
            self._wake.send(b"x")
        except OSError:
            pass

    def _serve(self, sock: socket.socket) -> None:
        connection = None
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            _quickack(sock)
            framer = Framer(sock, self._max_size)
            try:
                request = _handshake(framer, self._open_timeout)
            except _Refused as refused:
                framer.release()
                _answer(sock, refused)
                return
            connection = Connection(sock, request, self._max_size, keepalive=self._keepalive, framer=framer)
            with self._lock:
                stopping = self._stopped.is_set()
                if not stopping:
                    self._connections.add(connection)
            if stopping:
                connection.close(1001, "gateway stopping")
                return
            self._handler(connection)
        except (OSError, TimeoutError, ValueError):
            pass  # a handshake left unfinished, a socket gone, a handler's own error
        except Exception:
            traceback.print_exc()
        finally:
            if connection is None:
                try:
                    sock.close()
                except OSError:
                    pass
            else:
                with self._lock:
                    self._connections.discard(connection)
                    self._threads.discard(threading.current_thread())
                connection.finish()


def serve(handler, host: str, port: int, *, max_size: int, open_timeout: float = OPEN_TIMEOUT,
          keepalive: tuple[float, float] = KEEPALIVE) -> Server:
    """Listen on ``host:port``; every connection is handed to ``handler`` once
    its opening handshake is done, as a :class:`Connection`."""
    return Server(handler, host, port, max_size=max_size, open_timeout=open_timeout, keepalive=keepalive)
