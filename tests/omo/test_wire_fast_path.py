"""The usual envelope and numeric shortcuts keep the portable wire format."""

import json
import math

import pytest

from omo import transport
from omo._errors import OmoError
from omo._kernel import native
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


@pytest.mark.skipif(native is None, reason="optional C++ extension")
def test_small_whole_values_keep_sign_type_and_decimal_boundaries():
    values = [-0.0, 0.0, 0, 1, -1, 999999999, -999999999.0, 1e9, -1e9,
              math.nextafter(1e9, 0), math.nextafter(1.0, 0)]
    assert native.encode_json(values) == json.dumps(values, separators=(",", ":"))
    for token in ("-0", "-0.0", "0e0", "-0.0e3", "1e0", "10.01", "10.00", "12.0e-2",
                  "999999999", "-999999999.0", "1000000000", "1.0000000000000002"):
        assert repr(native.decode_json(token)) == repr(json.loads(token))


@pytest.mark.skipif(native is None, reason="optional C++ extension")
@pytest.mark.parametrize("topic", ["state", "receipt"])
def test_complete_browser_envelope_requires_its_exact_length_and_escaping(topic):
    for text in ("", '{"stamp":1.25,"target_id":"sim"}', '\\', 'a"b\\c', '"', "x" * 60000):
        frame = encode(topic, text)
        assert native.decode_envelope(frame) == decode(bytearray(frame)) == (topic, text, False)
        for bad in (frame[:-1], frame + frame, frame[1:], encode(topic, text, keep=True)):
            assert native.decode_envelope(bad) is NotImplemented
    for text in ("雪", "\r", "\0", "a\nb"):
        frame = encode(topic, text)
        assert native.decode_envelope(frame) is NotImplemented
        assert decode(bytearray(frame)) == (topic, text, False)
    for raw in (b'bad"', b'a\\x', b'\xff', b'\x01', b'a\\', b'a", "text": "b'):
        frame = packet(b'{"topic": "' + topic.encode() + b'", "text": "' + raw + b'", "keep": false}')
        assert native.decode_envelope(frame) is NotImplemented
