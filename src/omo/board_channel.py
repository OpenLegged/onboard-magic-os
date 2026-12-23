"""Authenticated records for the managed board's LAN and USB WebSockets.

The board and page each contribute a fresh 32-byte challenge. Only someone
who knows the provisioned token can produce the first valid HIL record.
Neither a token nor an SSH authorization ever travels on this listener.
See BotLab src/platform/boardChannel.ts for the other end.

The WebSocket under the records is OMO's own (:mod:`omo.wire.ws`), not
``websockets``: the page link is handed to the controller process for a run,
socket and counters together, and a library that reads the socket from a
thread of its own cannot let go of it.
"""

from __future__ import annotations

import os
import re
import secrets
import stat
from pathlib import Path

from botlab.hil.gateway import Gateway, _LocalServer, valid_browser_origin, valid_direct_host
from botlab.hil.protocol import MAX_FRAME_BYTES, HilError
from botlab.hil.wsstream import WebSocketStream
from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

from ._errors import OmoError
from .wire import ws
from .wire.records import TAG as _TAG
from .wire.records import Records

_AUTH_TIMEOUT = 5
# The installer's default, the operator's own (--token) or the random value an
# earlier installer generated behind the omo1. prefix. In step with the
# installer's DIRECT_TOKEN: it runs before this package exists on the board.
_TOKEN = rb"[A-Za-z0-9][A-Za-z0-9._+-]{0,127}"


def read_token(path: Path) -> str:
    """Read the installer's owner-only credential without following links."""
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, "rb") as handle:
            info = os.fstat(fd)
            if (stat.S_ISREG(info.st_mode) and info.st_uid == os.geteuid()
                    and stat.S_IMODE(info.st_mode) == 0o600 and info.st_nlink == 1):
                data = handle.read(256)
                if re.fullmatch(_TOKEN + rb"\n?", data):
                    return data.rstrip(b"\n").decode("ascii")
    except OSError:
        pass
    raise OmoError("Expected a private, owner-only direct.token from the board installer")


class _Records(Records):
    """The records of one direct connection, paired from the installer's token.

    The page's challenge and ours are the salt; the token is the key; what
    comes out is a key a direction. Ours goes out before the first record,
    and the first record proves the token: only someone who has it can make
    one that opens."""

    def __init__(self, socket, token, device, origin, challenge):
        reply = secrets.token_bytes(32)
        context = f"BotLab OMO direct v1\0{device}\0{origin}".encode("ascii")
        keys = HKDF(algorithm=hashes.SHA256(), length=64, salt=challenge + reply,
                    info=context).derive(token.encode("ascii"))
        super().__init__(socket, keys[:32], keys[32:])
        socket.send(reply)


class _PairedStream(WebSocketStream):
    """An authenticated browser lease lives only for this interface and socket."""

    def __init__(self, socket, first, stopped):
        super().__init__(socket)
        self._buffer = memoryview(first)
        self.grant = stopped

    def check_lease(self):
        # A connection handed to a controller process is not this stream's to judge: its lease is the grant's.
        connection = self.websocket.socket
        if self.grant.is_set() or (connection.closed and not connection.detached):
            raise OSError("direct session ended")

    def recv(self, bufsize):
        self.check_lease()
        data = super().recv(bufsize)
        self.check_lease()
        return data

    def sendall(self, data):
        self.check_lease()
        super().sendall(data)


class _BoardGateway(Gateway):
    """Only the bound device is exposed. No native bearer, /session or /agent route."""

    def __init__(self, token, local):
        # The pinned runtime's direct=True demands a 16-512 character token for its
        # plaintext listener. This one authenticates with encrypted records and takes
        # whatever the installer recorded, the short default included, so it is built
        # without that check. The object still reports itself as direct.
        super().__init__(token, local=local)
        self.direct = True

    def handler(self, websocket):
        device, paired = self.local
        headers = websocket.request.headers
        origins = headers.get_all("Origin")
        if (websocket.request.path != f"/device/{device}" or headers.get_all("Authorization")
                or len(origins) != 1 or not valid_browser_origin(origins[0])):
            websocket.close(1008, "invalid board route or origin")
            return
        try:
            challenge = websocket.recv(timeout=_AUTH_TIMEOUT)
            if not isinstance(challenge, bytes) or len(challenge) != 32:
                raise InvalidTag
            records = _Records(websocket, self.token, device, origins[0], challenge)
            # Authenticate before claiming the exclusive device, even for a busy board.
            first = records.recv(timeout=_AUTH_TIMEOUT)
            stream = _PairedStream(records, first, self.agents[device].closed)
            stream.check_lease()
            paired(stream)
        except (InvalidTag, TimeoutError):
            websocket.close(1008, "invalid gateway token or record")
        except (OSError, EOFError, HilError):  # ws.Closed is an OSError
            pass


def private_server(host, port, token, device, paired):
    if not valid_direct_host(host):
        raise OmoError("A private board listener requires a LAN or USB IPv4 address")
    gateway = _BoardGateway(token, local=(device, paired))

    def bind(handler):
        # Keep the pinned runtime's shutdown handling, including pre-auth sockets.
        # The GCM tag is outside the normal 48 MiB payload budget.
        return ws.serve(handler, host, port, max_size=MAX_FRAME_BYTES + _TAG)

    return _LocalServer(gateway, bind)
