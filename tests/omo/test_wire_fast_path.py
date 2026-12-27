"""The usual envelope and numeric shortcuts keep the portable wire format."""

import json

import pytest

from omo import transport
from omo._errors import OmoError
from omo.wire import decode, encode
from tests.omo.test_forward_web_command import DISPLAY, FRAME


def packet(body):
    return len(body).to_bytes(4, "big") + body


@pytest.mark.parametrize("topic, text, keep", [
    ("command", '{"nested":"\\\"quote","name":"a\\\\b"}', False),
    ("state", "\x00\x1f\x7f\n\t\r", True),
    ("位置", "雪 🚗 \ud800", 1),
    ("receipt", "", 0),
])
def test_wire_bytes_are_identical_to_json_dumps(topic, text, keep):
    expected = json.dumps({"topic": topic, "text": text, "keep": bool(keep)}).encode("ascii")
    frame = encode(topic, text, keep=keep)
    assert frame == packet(expected)
    assert decode(bytearray(frame)) == (topic, text, bool(keep))


@pytest.mark.parametrize("encoding", ["utf-8", "utf-8-sig", "utf-16", "utf-32"])
def test_existing_encodings_and_duplicate_key_handling(encoding):
    body = '{"topic":"state","text":"雪","keep":true,"keep":false}'.encode(encoding)
    assert decode(bytearray(packet(body))) == ("state", "雪", False)


@pytest.mark.parametrize("bad", [b'{"topic":"a","text":"\xff","keep":true}',
                                 b'{"topic":"a","text":"b","keep":1}', b'{"topic":'])
def test_invalid_frames_still_consume_only_their_own_payload(bad):
    data = bytearray(packet(bad) + encode("state", "next"))
    with pytest.raises(OmoError):
        decode(data)
    assert decode(data) == ("state", "next", False)


@pytest.mark.parametrize("change", [
    {"calls": True}, {"inference_ms": None}, {"compute_ms": {}}, {"receipt_ms": "1"},
    {"metrics": {"x": True}}, {"readback": {"x": 10**400}},
])
def test_matching_telemetry_keys_still_require_valid_values(change):
    wire = transport.encode_frame(FRAME, telemetry={**DISPLAY, **change})
    assert transport.decode_relay_command(wire) == (FRAME, None, False)


