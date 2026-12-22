"""The page link's records across a hand-over, against the golden both ends froze.

``tests/fixtures/omo-direct-link.json`` is BotLab's
``src/domain/hil/golden/omo-direct-link.json`` byte for byte: the pairing, and
five records a way. On the board the link changes hands twice within those
five — the service holds it, the controller process holds it for a run, the
service holds it again — and what travels with the socket is the keys and the
counts. Every record of a direction carries that direction's next count, so
no IV is used twice under a key; here three ``Records`` in turn prove it by
reading (or writing) the golden with the counts the one before handed over,
and by refusing a record read again under another count.
"""

from __future__ import annotations

import base64
import json
import os
from collections import deque
from pathlib import Path

import pytest
from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

from omo.wire.records import LIMIT, TAG, Records

FIXTURE = Path(__file__).parents[1] / "fixtures/omo-direct-link.json"
GOLDEN = json.loads(FIXTURE.read_text(encoding="utf-8"))
HOLDERS = ["service", "service", "controller", "controller", "service"]
#: What docs/board-channel.md's table has for the handshake's four bytes.
HANDSHAKE = {
    "page_to_board": ["ONTxzDZotwt6Ar6SmO6WXS+Xm6g=", "TBDEQuXC3IsKjioDuUweJZDDf+A="],
    "board_to_page": ["ue1DhyQV6xyQa/Jc8Tu8LLLsb/c=", "AjgK+YEKpqf3dNugsKEq17Cci0w="],
}


def test_the_golden_is_the_one_botlab_replays():
    root = FIXTURE.parents[2]
    named = os.getenv("BOTLAB_CHECKOUT") or os.getenv("BOTLAB_ENGINE_REPO")
    engine = Path(named) if named else root.parent / "BotLab"
    golden = engine / "src/domain/hil/golden/omo-direct-link.json"
    if not golden.is_file():
        if named or os.getenv("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
            pytest.fail(f"BotLab checkout has no direct link golden at {golden}")
        pytest.skip("set BOTLAB_CHECKOUT to compare the golden with BotLab's")
    assert json.loads(golden.read_text()) == GOLDEN
    assert GOLDEN["capability"] == {"direct_link": {"version": 1}}
    assert (TAG, LIMIT) == (GOLDEN["records"]["tag_bytes"], GOLDEN["records"]["limit"])


def material() -> bytes:
    """The two direction keys, as the pairing derives them from what the golden names."""
    pairing = GOLDEN["pairing"]
    salt = base64.b64decode(pairing["client_challenge"]) + base64.b64decode(pairing["server_challenge"])
    return HKDF(algorithm=hashes.SHA256(), length=64, salt=salt,
                info=pairing["info"].encode("ascii")).derive(pairing["token"].encode("ascii"))


def decode(text: str) -> bytes:
    return base64.b64decode(text)


class End:
    """One process's end of the socket: what it writes, the other end reads."""

    def __init__(self):
        self.queue: deque[bytes] = deque()
        self.peer: End | None = None
        self.closes: list = []

    def send(self, data):
        self.peer.queue.append(bytes(data))

    def recv(self, timeout=None):
        if not self.queue:
            raise TimeoutError
        return self.queue.popleft()

    def close(self, *args):
        self.closes.append(args)


def taken_over(records: Records, end: End) -> Records:
    """The link as the next process takes it: the same keys, the counts the last one stopped at."""
    state = records.handover()
    return Records(end, *state["keys"], received=state["received"], sent=state["sent"])


@pytest.mark.parametrize("direction", ["page_to_board", "board_to_page"])
def test_counts_run_on_across_the_hand_over(direction):
    keys = material()
    records = GOLDEN[direction]
    assert [record["holder"] for record in records] == HOLDERS
    assert [record["sealed"] for record in records[:2]] == HANDSHAKE[direction]
    page_end, service_end = End(), End()
    page_end.peer, service_end.peer = service_end, page_end
    # The page: one process the whole way, a key a direction. The board: the service
    # first, with the same keys the other way about.
    page = Records(page_end, keys[32:], keys[:32])
    service = Records(service_end, keys[:32], keys[32:])
    holder = None
    for record in records:
        if record["holder"] != holder:
            # The link changes hands: the next process reads and writes on from the counts.
            if record["holder"] == "controller":
                controller_end = End()
                controller_end.peer, page_end.peer = page_end, controller_end
                holder_records = taken_over(service, controller_end)
            elif record["holder"] == "service" and holder is not None:
                service_end = End()
                service_end.peer, page_end.peer = page_end, service_end
                holder_records = taken_over(holder_records, service_end)
            else:
                holder_records = service
            holder = record["holder"]
        if direction == "page_to_board":
            page.send(decode(record["plain"]))
            assert holder_records.socket.queue[0] == decode(record["sealed"])  # the wire carries the golden's
            assert holder_records.recv() == decode(record["plain"])
            assert (page.sent, holder_records.received) == (record["count"] + 1,) * 2
            assert holder_records.sent == 0
        else:
            holder_records.send(decode(record["plain"]))
            assert page_end.queue[0] == decode(record["sealed"])
            assert page.recv() == decode(record["plain"])
            assert (holder_records.sent, page.received) == (record["count"] + 1,) * 2
            assert page.sent == 0
    # The last holder's counts are the golden's last: nothing was skipped or said twice.
    assert (holder_records.received, holder_records.sent) == ((5, 0) if direction == "page_to_board" else (0, 5))


@pytest.mark.parametrize("direction", ["page_to_board", "board_to_page"])
def test_a_record_read_again_under_another_count_is_refused(direction):
    """The count is the IV: the same record under another count fails the tag. A
    process that restarted the count — or took the link over without it — could
    neither read nor write a record the page would take."""
    keys = material()
    reader = AESGCM(keys[:32] if direction == "page_to_board" else keys[32:])
    sealed = decode(GOLDEN[direction][2]["sealed"])
    assert reader.decrypt((2).to_bytes(12, "big"), sealed, None) == decode(GOLDEN[direction][2]["plain"])
    for count in (0, 1, 3, 4):
        with pytest.raises(InvalidTag):
            reader.decrypt(count.to_bytes(12, "big"), sealed, None)


def test_two_pairings_are_two_keys():
    """Every connection pairs anew: the page's challenge and the board's are the salt."""
    pairing = GOLDEN["pairing"]
    salt = base64.b64decode(pairing["client_challenge"]) + base64.b64decode(pairing["server_challenge"])

    def derive(challenge):
        return HKDF(algorithm=hashes.SHA256(), length=64, salt=challenge + salt[32:],
                    info=pairing["info"].encode("ascii")).derive(pairing["token"].encode("ascii"))

    again = derive(bytes(32))
    assert again != material() and again[:32] != again[32:]


def test_the_records_decline_what_is_not_a_record_and_close_the_link():
    keys = material()
    end = End()
    peer = End()
    end.peer, peer.peer = peer, end
    records = Records(end, keys[:32], keys[32:])
    records.send(b"a record")
    sealed = peer.queue[0]
    assert len(sealed) == len(b"a record") + TAG
    for bad in (sealed[:-1], b"", sealed + b"\0", "text"):
        end.queue.append(bad)
        with pytest.raises(InvalidTag):
            records.recv()
    assert end.closes == [(1008, "invalid gateway token or record")] * 4
    assert records.received == 0  # a refused record does not advance the count
    records.send(b"the next")
    assert AESGCM(keys[32:]).decrypt((1).to_bytes(12, "big"), peer.queue[-1], None) == b"the next"
    assert records.handover() == {"keys": (keys[:32], keys[32:]), "received": 0, "sent": 2}
