"""The optional compact codec must agree with the portable JSON contract."""
import json
import math
import random
import struct

import pytest

from omo import transport
from omo._kernel import native
from tests.omo.test_forward_web_command import DISPLAY, FRAME

pytestmark = pytest.mark.skipif(native is None, reason="build omo._native first")


def test_normal_frame_uses_the_cpp_codec_and_keeps_the_numeric_types(monkeypatch):
    def unexpected(*args, **kwargs):
        pytest.fail("unexpected portable codec")

    monkeypatch.setattr(transport, "_encode", unexpected)
    monkeypatch.setattr(transport, "_decode", unexpected)
    monkeypatch.setattr(transport.json, "loads", unexpected)
    wire = transport.encode_frame(FRAME, telemetry=DISPLAY)
    assert transport.decode_relay_command(wire) == (FRAME, DISPLAY, True)
    assert transport.decode_frame(wire) == FRAME
    parsed = native.decode_json('{"x":[-0.0,1.0,1,1e8,true,false,null]}')
    assert [type(x) for x in parsed["x"]] == [float, float, int, float, bool, bool, type(None)]
    assert math.copysign(1, parsed["x"][0]) == -1


def test_binary64_values_roundtrip():
    rng = random.Random(3560)
    data = rng.getrandbits(8 * 32768).to_bytes(32768, "little")
    values = [v for v in struct.unpack("=4096d", data) if math.isfinite(v)]
    values.extend([0., -0., 1., 1e-4, 1e16, 5e-324, -1.7976931348623157e308])
    text = native.encode_json(values)
    assert text is not NotImplemented
    assert json.loads(text) == values
    assert native.decode_json(text) == values


@pytest.mark.parametrize("token", [
    "", "0e", "-.1", "01", "-00", "--1", "+2", "0.", ".5", "1.e1", "3e+",
    "NaN", "inf", "Infinity", "FALSE", "True", "0,]", "1e309", "[1,]", '"\0"',
    '{"key":1,"key":2}', '{"a":3,}', '{"x":}', "null{}", "falsee",
])
def test_never_accept_invalid_or_ambiguous_compact_values(token):
    assert native.decode_json('{"x":' + token + "}") is NotImplemented


def test_noncompact_or_unusual_values_keep_the_standard_behavior():
    for item in ("雪", '"', "\n", "\\", "\x7f", "\ud800", 1 << 300, (1, 2)):
        obj = {"values": [item]}
        assert native.encode_json(obj) is NotImplemented
        assert transport._dump(obj) == transport._encode(obj)
        text = json.dumps(obj, indent=2)
        assert native.decode_json(text) is NotImplemented
        assert transport._object(text) == json.loads(text)
    obj = {"nested": []}
    obj["nested"].append(obj)
    assert native.encode_json(obj) is NotImplemented
    with pytest.raises(ValueError, match="Circular"):
        transport._dump(obj)
    text = '{"x":' + "[" * 25 + "1" + "]" * 25 + "}"
    assert native.decode_json(text) is NotImplemented
    assert transport._object(text) == json.loads(text)


def test_shadowed_or_escaped_telemetry_never_bypasses_relay_validation():
    text = transport.encode_frame(FRAME, telemetry=DISPLAY)
    for key in ('"calls"', '"call\\u0073"'):
        duplicate = text.replace('"calls":', key + ':23,"calls":')
        assert native.decode_json(duplicate) is NotImplemented
        assert transport.decode_relay_command(duplicate) == (FRAME, DISPLAY, False)
    for value in (math.inf, -math.inf, math.nan):
        assert native.encode_json([value]) is NotImplemented
        with pytest.raises(ValueError):
            transport._dump([value])
