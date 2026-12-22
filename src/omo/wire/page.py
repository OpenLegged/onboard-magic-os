"""The page link as a byte stream: the records over OMO's own WebSocket.

A :class:`PageLink` is what a :class:`omo.wire.bus.WireBus` reads and writes
on the page's connection — ``recv`` serves one decrypted record at a time,
``sendall`` sends one — and it can change hands. :meth:`PageLink.detach`
leaves the socket at a frame boundary, with what was read and not yet framed
and the records' keys and counts, for another process to take up with
:meth:`PageLink.attached`; the page sees nothing of it: the same keys go on
counting, so no IV is used twice and no record is lost.
"""

from __future__ import annotations

import socket

from botlab.hil.protocol import MAX_FRAME_BYTES

from . import ws
from .records import TAG, Records

#: What one WebSocket message may carry on the page link: a record with its tag.
MAX_RECORD = MAX_FRAME_BYTES + TAG


class PageLink:
    """A socket-shaped view of the page's connection for a bus."""

    def __init__(self, connection: ws.Connection, records: Records | None) -> None:
        self.connection = connection
        self.records = records
        self._left: memoryview | None = None
        self._timeout: float | None = None

    @classmethod
    def attached(cls, sock, state: dict) -> PageLink:
        """The link another process detached, taken up where it stopped:
        ``state`` is what :meth:`detach` said, and ``sock`` the same socket
        (or its descriptor) as that process left it."""
        connection = ws.Connection.attached(sock, state["pending"], MAX_RECORD)
        keys = state["keys"]
        records = None if keys is None else Records(
            connection, keys[0], keys[1], received=state["received"], sent=state["sent"])
        return cls(connection, records)

    # -- the stream a bus sees -------------------------------------------------

    @property
    def closed(self) -> bool:
        return self.connection.closed

    @property
    def pending(self) -> bool:
        """Whether a record is here for ``recv`` without waiting on the socket:
        one read with the record before it, or one half served."""
        return self._left is not None or self.connection.pending

    def settimeout(self, timeout) -> None:
        self._timeout = timeout

    def check_lease(self) -> None:
        if self.connection.closed:
            raise OSError("the page disconnected")

    def recv(self, bufsize: int) -> bytes:
        while self._left is None:
            self.check_lease()
            data = self.connection.recv(self._timeout) if self.records is None else self.records.recv(self._timeout)
            if not isinstance(data, bytes):
                raise OSError("the page sent a text frame where a record was due")
            self.check_lease()
            self._left = data
        data, self._left = self._left, None
        if len(data) > bufsize:  # served in pieces: the rest waits as a view of the record
            view = memoryview(data)
            self._left, data = view[bufsize:], bytes(view[:bufsize])
        return data

    def sendall(self, data) -> None:
        self.check_lease()
        data = bytes(data)
        if len(data) > MAX_FRAME_BYTES:
            raise OSError("gateway frame exceeds the frame limit")
        if self.records is None:
            self.connection.send(data)
        else:
            self.records.send(data)

    def fileno(self) -> int:
        return self.connection.socket.fileno()

    def shutdown(self, *_args) -> None:
        self.close()

    def close(self) -> None:
        """End the link from this side: the closing handshake, then the socket."""
        self.connection.finish()

    # -- changing hands ----------------------------------------------------------

    def detach(self) -> dict:
        """The socket for another process to read from here on: nothing of
        this side's stays on it. What was read and not yet framed goes with
        it, so the next reader starts where this one stopped."""
        if self._left is not None:
            raise ws.Closed(None, "a record is half served")
        sock, pending = self.connection.detach()
        return {"socket": sock, "pending": pending,
                **(self.records.handover() if self.records is not None else {"keys": None, "received": 0, "sent": 0})}

    @staticmethod
    def release(sock) -> None:
        """Close this process's hold on a socket another process still has:
        the descriptor only, never a shutdown — that would end the peer's link."""
        if isinstance(sock, int):
            sock = socket.socket(fileno=sock)
        sock.close()
