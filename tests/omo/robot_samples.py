"""What the page does with a robot sample, written out so the two sides are held to one layout."""

import struct

from omo.wire import robot_sample


def decode_body(body: bytes) -> dict:
    sample, at = robot_sample.head(body)
    assert at % 8 == 0
    values = iter(struct.unpack(f"<{(len(body) - at) // 8}d", body[at:]))
    sample["joints"] = {name: {key: next(values) for key in ("position", "velocity", "effort")}
                        for name in sample["joints"]}
    if "command" in sample:
        sample["command"]["targets"] = {name: {key: next(values) for key in fields}
                                        for name, fields in sample["command"]["targets"]}
    assert next(values, None) is None
    return sample


def decode_frame(frame: bytes):
    magic, version, flags, kind, header, seq, size, _stamp, _generation, meta = struct.unpack_from(
        "<IBBBBIIdII", frame)
    assert (magic, version, flags, kind, header, seq, meta) == (0x424F4D4F, 1, 0, 0x17, 32, 0, 0)
    assert size == len(frame) - header
    payload = frame[header:]
    (length,) = struct.unpack_from("<I", payload)
    return payload[4:4 + length].decode(), decode_body(payload[(4 + length + 7) // 8 * 8:])


def printed(lines) -> list:
    """The samples a host printed, as the service would forward them."""
    return [decode_body(robot_sample.body(line)) for line in lines if line.startswith(robot_sample.PREFIX)]
