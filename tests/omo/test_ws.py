"""OMO's own WebSocket listener: what the paired device's two links run on.

The browser is ``websockets``' client where it can be — the handshake, the
messages and the closing handshake must be the ones it expects — and a raw
socket where the library would not send what is being refused.
"""

import os
import queue
import socket
import struct
import threading
import time

import pytest

from omo.wire import ws
from tests.omo.gateway_support import CONNECT_OPTIONS, expect_close

pytest.importorskip("websockets")
from websockets.exceptions import ConnectionClosed  # noqa: E402
from websockets.sync.client import connect as ws_connect  # noqa: E402

CHAT = "the page is gone"
ACCEPT = b"Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n"


def mask_frame(opcode, payload=b"", *, fin=True, mask=True, rsv=0):
    if isinstance(payload, str):
        payload = payload.encode()
    first = (0x80 if fin else 0) | (rsv << 4) | opcode
    size = len(payload)
    if size < 126:
        head = bytes((first, (0x80 if mask else 0) | size))
    elif size < 65536:
        head = bytes((first, (0x80 if mask else 0) | 126)) + struct.pack("!H", size)
    else:
        head = bytes((first, (0x80 if mask else 0) | 127)) + struct.pack("!Q", size)
    if not mask:
        return head + payload
    key = b"\x01\x02\x03\x04"
    return head + key + bytes(byte ^ key[index & 3] for index, byte in enumerate(payload))


def upgrade(path="/device/board", version="13", host="board", **headers):
    head = f"GET {path} HTTP/1.1\r\n"
    if host is not None:
        head += f"Host: {host}\r\n"
    head += "Upgrade: websocket\r\nConnection: Upgrade\r\n" \
            "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
    head += f"Sec-WebSocket-Version: {version}\r\n" if version is not None else ""
    return (head + "".join(f"{name}: {value}\r\n" for name, value in headers.items()) + "\r\n").encode()


def close_code(frame):
    """The status a server's Close frame carries."""
    assert frame[0] == 0x88, frame
    return struct.unpack_from("!H", frame, 2)[0]


class Listener:
    """A server on a loopback port whose handler the test names."""

    def __init__(self, handler, **options):
        options.setdefault("max_size", 1024 * 1024)
        self.server = ws.serve(handler, "127.0.0.1", 0, **options)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.host, self.port = "127.0.0.1", self.server.socket.getsockname()[1]
        self.url = f"ws://{self.host}:{self.port}"

    def dial(self, path="/device/board", **kwargs):
        return ws_connect(self.url + path, open_timeout=5, compression=None, **CONNECT_OPTIONS, **kwargs)

    def raw(self, request=None):
        """A socket that upgraded by hand; what followed the head is sent back."""
        raw = socket.create_connection((self.host, self.port), timeout=5)
        raw.sendall(upgrade() if request is None else request)
        head = b""
        while b"\r\n\r\n" not in head:
            chunk = raw.recv(1024)
            assert chunk, "the listener closed before answering the handshake"
            head += chunk
        return raw, head

    def drain(self, raw, seconds=2):
        raw.settimeout(0.1)
        out = b""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                chunk = raw.recv(65536)
            except socket.timeout:  # its own class before Python 3.10
                continue
            if not chunk:
                break
            out += chunk
        return out

    def close(self):
        self.server.shutdown()
        self.server.shutdown()  # idempotent
        self.thread.join(5)
        assert not self.thread.is_alive()


@pytest.fixture
def listener():
    made = []

    def start(handler, **options):
        made.append(Listener(handler, **options))
        return made[-1]

    yield start
    for item in made:
        item.close()


def echo(connection):
    try:
        while True:
            connection.send(connection.recv())
    except ws.Closed:
        pass


def test_the_websockets_client_handshakes_exchanges_and_closes(listener):
    seen = []

    def record(connection):
        seen.append((connection.request.path, connection.request.headers.get_all("Origin"),
                     connection.request.headers.get("Sec-WebSocket-Version"), "host" in connection.request.headers))
        echo(connection)

    link = listener(record)
    sizes = (0, 1, 125, 126, 127, 65535, 65536, 3 * 65536 + 7)
    with link.dial(origin="https://botlab.example") as client:
        for size in sizes:
            client.send(bytes(index % 256 for index in range(size)))
        for size in sizes:
            assert len(client.recv()) == size
        client.send(CHAT)
        assert client.recv() == CHAT
        client.close(1000, "done")
    assert seen == [("/device/board", ["https://botlab.example"], "13", True)]


def test_a_handler_s_close_reaches_the_client_with_its_code(listener):
    def refuse(connection):
        connection.close(1008, "device busy")

    with listener(refuse).dial() as client:
        assert expect_close(client) == (1008, "device busy")


def test_a_plain_request_is_refused_with_http(listener):
    served = []

    def never(_):
        served.append(1)
        echo(_)

    link = listener(never)
    for request, status in (
        (b"GET / HTTP/1.1\r\nHost: x\r\n\r\n", b"426"),
        (upgrade(version="12"), b"426"),
        (upgrade(host=None), b"400"),
        (upgrade(**{"Sec-WebSocket-Key": "too-short"}), b"400"),
        (upgrade().replace(b"Connection: Upgrade", b"Connection: keep-alive"), b"400"),
        (upgrade().replace(b"GET", b"POST"), b"400"),
        (upgrade().replace(b"HTTP/1.1", b"HTTP/1.0"), b"505"),
        (upgrade().replace(b"Host: board\r\n", b""), b"400"),
        (b"GET /x HTTP/1.1\r\nHost: x\r\nBad Header\r\n\r\n", b"400"),
        (b"GET /x HTTP/1.1\r\nHost: x\r\n" + b"A: b\r\n" * 3000, b"431"),
    ):
        with socket.create_connection((link.host, link.port), timeout=5) as raw:
            raw.settimeout(5)
            raw.sendall(request)
            head = b""
            while b"\r\n\r\n" not in head:
                chunk = raw.recv(1024)
                if not chunk:
                    break
                head += chunk
            assert head.startswith(b"HTTP/1.1 " + status), (request[:60], head)
            assert b"Sec-WebSocket-Accept" not in head
    assert served == []


def test_an_unmasked_or_reserved_frame_closes_with_1002(listener):
    link = listener(echo)
    for frame in (mask_frame(0x2, b"plain", mask=False), mask_frame(0x2, b"x", rsv=1),
                  mask_frame(0x3, b"?"), mask_frame(0x9, b"p" * 126), mask_frame(0x8, b"", fin=False),
                  mask_frame(0x0, b"orphan"),
                  mask_frame(0x2, b"\x00" * 200, fin=False) + mask_frame(0x2, b"new"),
                  mask_frame(0x2, b"short in 126", mask=True)[:1] + b"\xfe\x00\x00\x00\x00"):
        raw, head = link.raw()
        assert head.startswith(b"HTTP/1.1 101") and ACCEPT in head and b"Extension" not in head
        raw.sendall(frame)
        out = link.drain(raw)
        raw.close()
        assert out and close_code(out) == 1002, frame[:4]


def test_a_frame_past_the_limit_closes_with_1009(listener):
    with listener(echo, max_size=1024).dial() as client:
        client.send(b"x" * 2000)
        with pytest.raises(ConnectionClosed) as closed:
            client.recv(timeout=5)
        assert closed.value.rcvd.code == 1009


def test_fragmented_messages_are_joined_and_control_frames_pass_between(listener):
    got = []

    def once(connection):
        try:
            got.append(connection.recv())
        except ws.Closed:
            pass

    link = listener(once)
    raw, _ = link.raw()
    raw.sendall(mask_frame(0x1, "frag", fin=False) + mask_frame(0x9, b"hi") + mask_frame(0x0, "mented"))
    out = link.drain(raw, 0.5)
    raw.close()
    # The pong to the ping, then the Close of a handler that is done: the text is not echoed.
    assert out == b"\x8a\x02hi" + b"\x88\x02\x03\xe8", out
    assert got == ["fragmented"]


def test_a_text_frame_that_is_not_utf8_closes_with_1007(listener):
    link = listener(echo)
    raw, _ = link.raw()
    raw.sendall(mask_frame(0x1, b"\xff\xfe"))
    out = link.drain(raw)
    raw.close()
    assert close_code(out) == 1007


def test_keepalive_pings_an_idle_client_and_ends_a_silent_one():
    ended = []

    def wait(connection):
        try:
            while True:
                connection.recv()
        except ws.Closed as closed:
            ended.append((closed.code, closed.reason))

    link = Listener(wait, open_timeout=5.0, keepalive=(0.05, 0.2))
    try:
        # websockets' client answers a ping from its reader: the link stays.
        with link.dial() as client:
            time.sleep(0.6)
            assert client.protocol.state.name == "OPEN"
        # A client that says nothing back is closed with 1011 after the pong's time.
        raw, _ = link.raw()
        out = link.drain(raw)
        raw.close()
        assert out[:1] == b"\x89" and close_code(out[out.index(b"\x88"):]) == 1011, out
    finally:
        link.close()
    assert ended == [(1000, ""), (None, "keepalive ping timeout")], ended


def test_the_handler_thread_can_hand_the_socket_to_another_reader(listener):
    handed = queue.Queue()

    def hand_over(connection):
        assert connection.recv() == b"go"
        with pytest.raises(TimeoutError):
            connection.recv(0.3)  # half a frame is in the buffer, and no more came
        handed.put(connection.detach())

    link = listener(hand_over)
    raw, _ = link.raw()
    # Half a frame is read before the handover; the rest arrives after it.
    whole = mask_frame(0x2, b"y" * 70000)
    raw.sendall(mask_frame(0x2, b"go") + whole[:40000])
    sock, pending = handed.get(timeout=5)
    assert pending == whole[:40000]
    raw.sendall(whole[40000:])
    resumed = ws.Connection.attached(os.dup(sock.fileno()), pending, 1024 * 1024)  # a descriptor, as a child gets it
    sock.close()
    assert resumed.recv(5) == b"y" * 70000
    resumed.send(b"still here")
    resumed.close(1000, "done")
    resumed.finish()
    raw.settimeout(5)
    out = b""
    while True:
        chunk = raw.recv(1024)
        if not chunk:
            break
        out += chunk
    raw.close()
    assert out[:4] == b"\x82\nstill"[:4] and close_code(out[out.index(b"\x88", 4):]) == 1000


def test_shutdown_closes_open_connections_with_1001():
    def idle(connection):
        try:
            while True:
                connection.recv()
        except ws.Closed:
            pass

    link = Listener(idle)
    try:
        with link.dial() as client:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline and not link.server._connections:
                time.sleep(0.01)
            link.server.shutdown()
            assert expect_close(client) == (1001, "gateway stopping")
    finally:
        link.close()


def test_a_handshake_that_never_comes_is_dropped(listener):
    served = []
    link = listener(lambda connection: served.append(1), open_timeout=0.2)
    with socket.create_connection((link.host, link.port), timeout=5) as raw:
        raw.sendall(upgrade()[:20])
        assert raw.recv(1024) == b""
    assert served == []


def test_frames_that_arrived_with_the_handshake_are_kept(listener):
    got = []

    def once(connection):
        try:
            got.append(connection.recv())
        except ws.Closed:
            pass

    link = listener(once)
    with socket.create_connection((link.host, link.port), timeout=5) as raw:
        raw.sendall(upgrade() + mask_frame(0x2, b"early") + mask_frame(0x2, b"bird"))
        head = b""
        while b"\r\n\r\n" not in head:
            head += raw.recv(1024)
        time.sleep(0.2)
    assert got == [b"early"]


def test_unmasking_matches_the_byte_wise_rule_across_its_chunks():
    payload = bytes((index * 7 + 3) % 256 for index in range(3 * (1 << 20) + 12345))
    key = b"\xfe\xed\xbe\xef"
    masked = bytes(byte ^ key[index & 3] for index, byte in enumerate(payload))
    assert ws._unmask(masked, key) == payload
    assert ws._unmask(masked[1:], key[1:] + key[:1]) == payload[1:]


def test_a_frame_s_payload_stays_whole_once_the_next_one_is_read_into_the_same_buffer():
    """A frame is unmasked where it lies in the framer's buffer, which the next frame is read
    into: the payload handed out is the frame's own bytes, never a view of that buffer."""
    ours, theirs = socket.socketpair()
    try:
        first = bytes(index % 251 for index in range(30000))
        second = bytes(index * 7 % 253 for index in range(30000))
        theirs.sendall(mask_frame(0x2, first) + mask_frame(0x2, second))
        framer = ws.Framer(ours, 1 << 20)
        opcode, one = framer.read(5)
        other, two = framer.read(5)
        assert (opcode, other) == (ws.BINARY, ws.BINARY)
        assert type(one) is bytes and type(two) is bytes
        assert (one, two) == (first, second)
        assert not framer.buffer
    finally:
        ours.close()
        theirs.close()


def test_a_write_that_waits_on_a_socket_closed_meanwhile_ends_the_link():
    """The peer reads nothing, so the write waits; the socket goes from under it."""
    ours, theirs = socket.socketpair()
    with ours, theirs:
        framer = ws.Framer(ours, 1 << 26)
        real = framer.socket

        class Gone:
            """The socket as the writer finds it once another thread closed it before the wait."""
            def send(self, data):
                raise BlockingIOError

            def fileno(self):
                return -1

        framer.socket = Gone()
        with pytest.raises(ws.Closed):
            framer.write(ws.PING, b"x")
        framer.socket = real
        framer.release()
