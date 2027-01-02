"""The sockets under the wire bus: nothing of a 200 Hz loop is held back — not what goes out,
by Nagle's algorithm, and not the acknowledgment of what came in, by the kernel's delayed ACK
(Linux's ``TCP_QUICKACK``, granted for the moment only and so asked for again with every read).
"""

from __future__ import annotations

import socket

import pytest

from omo.wire import bus, ws

QUICKACK = getattr(socket, "TCP_QUICKACK", None)
NODELAY = (socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
ACK_NOW = None if QUICKACK is None else (socket.IPPROTO_TCP, QUICKACK, 1)


class Recording:
    """A socket as the options see it: every one it is asked for is written down, and what
    it reads comes off the real socket it stands for."""

    def __init__(self, sock=None) -> None:
        self.sock, self.asked = sock, []

    def setsockopt(self, level, option, value) -> None:
        self.asked.append((level, option, value))

    def recv(self, size):
        return self.sock.recv(size)


def test_a_stream_the_bus_takes_is_unlagged_and_asked_to_acknowledge_at_once():
    stream = Recording()
    bus._unlag(stream)
    assert stream.asked == [NODELAY, *([ACK_NOW] if ACK_NOW is not None else [])]


def test_the_framer_asks_again_for_the_acknowledgment_with_every_read():
    """Linux clears the request as the connection goes. A read is where it is armed again: in a
    request-response loop at 200 Hz a peer left on a delayed ACK waits up to 40 ms a beat."""
    ours, theirs = socket.socketpair()
    try:
        framer = ws.Framer(ours, 1 << 20)
        recording = Recording(framer.socket)
        framer.socket = recording
        with pytest.raises(TimeoutError):
            framer.fill(0.02)  # nothing came: nothing is asked for
        assert recording.asked == []
        for chunk in (b"first", b"second"):
            theirs.sendall(chunk)
            framer.fill(2)
        assert bytes(framer.buffer) == b"firstsecond"
        assert recording.asked == ([ACK_NOW, ACK_NOW] if ACK_NOW is not None else [])
    finally:
        ours.close()
        theirs.close()


def test_the_handshake_asks_for_it_beside_nodelay(monkeypatch):
    asked = []
    monkeypatch.setattr(ws, "_quickack", asked.append)

    class Sock:
        """An accepted socket with no descriptor: the handshake cannot watch it."""

        def setsockopt(self, level, option, value):
            asked.append((level, option, value))

        def setblocking(self, flag):
            pass

        def fileno(self):
            raise OSError("no descriptor")

        def close(self):
            pass

    sock = Sock()
    server = ws.Server(lambda connection: None, "127.0.0.1", 0, max_size=1 << 20)
    try:
        server._serve(sock)
    finally:
        server.shutdown()
    assert asked == [NODELAY, sock]


def test_a_stream_that_is_not_tcp_is_left_as_it_is():
    """A socket pair — a WebSocket handed over, a relay — carries no TCP option: neither
    helper holds the link up for one."""
    ours, theirs = socket.socketpair()
    try:
        with pytest.raises(OSError):
            ours.setsockopt(*NODELAY)  # what the two let pass
        bus._unlag(ours)
        ws._quickack(ours)
    finally:
        ours.close()
        theirs.close()


@pytest.mark.skipif(QUICKACK is None, reason="Linux only")
def test_a_tcp_socket_is_armed_again_however_the_kernel_left_it():
    listener = socket.socket()
    listener.bind(("127.0.0.1", 0))
    listener.listen(1)
    client = socket.create_connection(listener.getsockname())
    server, _ = listener.accept()
    try:
        for sock in (client, server):
            sock.setsockopt(socket.IPPROTO_TCP, QUICKACK, 0)  # as a settled connection is left
            assert sock.getsockopt(socket.IPPROTO_TCP, QUICKACK) == 0
        ws._quickack(client)  # the framer, as it reads
        bus._unlag(server)  # a bus, as it dials or accepts
        assert client.getsockopt(socket.IPPROTO_TCP, QUICKACK) == 1
        assert server.getsockopt(socket.IPPROTO_TCP, QUICKACK) == 1
        assert server.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY) == 1
    finally:
        for sock in (client, server, listener):
            sock.close()
