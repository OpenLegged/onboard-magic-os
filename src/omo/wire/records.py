"""AES-256-GCM records over a transport that carries whole messages.

What the page and the paired device say to each other after the pairing
travels as one encrypted record per message: the ciphertext, then the 16-byte
tag, no associated data. The two directions have a key each, and a count from
zero: the count, as 12 big-endian bytes, is the record's IV, so no IV is sent
and none is ever used twice under one key. The counts are the link's state as
much as the keys are — a process that takes the link over for a run continues
them, and one that hands it back reports where it stopped.

See BotLab src/platform/boardChannel.ts for the other end, and
``docs/board-channel.md`` for the pairing that derives the keys.
"""

from __future__ import annotations

from botlab.hil.protocol import MAX_FRAME_BYTES
from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

#: The authentication tag after every record.
TAG = 16
#: How many records a key may carry; the count is 12 bytes, and the protocol says 2³².
LIMIT = 2 ** 32


class Records:
    """The records over ``transport`` — ``recv(timeout)`` hands over one whole
    message, ``send(data)`` takes one, ``close(code, reason)`` ends the link —
    with a cipher a direction and the count of each."""

    def __init__(self, transport, reader: bytes, writer: bytes, *, received: int = 0, sent: int = 0) -> None:
        self.socket = transport
        self.reader, self.writer = AESGCM(reader), AESGCM(writer)
        self.read_key, self.write_key = bytes(reader), bytes(writer)
        self.received, self.sent = received, sent

    def recv(self, timeout=None) -> bytes:
        payload = self.socket.recv(timeout=timeout)
        try:
            if (not isinstance(payload, bytes) or not TAG < len(payload) <= MAX_FRAME_BYTES + TAG
                    or self.received >= LIMIT):
                raise InvalidTag
            data = self.reader.decrypt(self.received.to_bytes(12, "big"), payload, None)
        except InvalidTag:
            self.socket.close(1008, "invalid gateway token or record")
            raise
        self.received += 1
        return data

    def send(self, data) -> None:
        if self.sent >= LIMIT or len(data) > MAX_FRAME_BYTES:
            raise OSError("direct record limit exceeded")
        # Whoever writes serializes them: the count is the link's order on the wire.
        nonce = self.sent.to_bytes(12, "big")
        self.sent += 1
        self.socket.send(self.writer.encrypt(nonce, bytes(data), None))

    def close(self, *args) -> None:
        self.socket.close(*args)

    def handover(self) -> dict:
        """The keys and the counts, for whoever takes the link over."""
        return {"keys": (self.read_key, self.write_key), "received": self.received, "sent": self.sent}
