"""One real-robot display sample as bytes, so the service forwards it without reading it.

A body is ``u32 head length | head JSON | float64 values``, little-endian. The head is the
sample with its numeric tables replaced by their names, padded so the values are 8-aligned:
``joints`` lists joint names (position, velocity, effort each) and ``command.targets`` lists
``[joint, fields it carries]`` pairs. The values follow in that order. On the page's wire the body
is an OMOB v1 frame of type ``ROBOT_SAMPLE`` behind the stream it belongs to; only the board
writes it and only the page reads it (BotLab's ``omoRobotSample.ts``).
"""

from __future__ import annotations

import base64
import json
import math
import struct

from botlab.compat import zip

#: What ``status`` offers as ``robot_sample``: the page opens real debugging only where it reads this.
ENCODING = "omob"
#: How the child hands a body to the service over its line-based pipe.
PREFIX = "omo-bin: "
ROBOT_SAMPLE = 0x17
_HEADER = struct.Struct("<IBBBBIIdII")
_LENGTH = struct.Struct("<I")
_JOINT = ("position", "velocity", "effort")
_JSON = json.JSONEncoder(allow_nan=False, separators=(",", ":")).encode


def _padded(data: bytes) -> bytes:
    return _LENGTH.pack(len(data)) + data + b"\0" * (-(_LENGTH.size + len(data)) % 8)


def _split(data) -> tuple[bytes, int]:
    (length,) = _LENGTH.unpack_from(data)
    end = _LENGTH.size + length
    return bytes(data[_LENGTH.size:end]), end + (-end % 8)


def _values(values: list) -> bytes:
    # As the JSON encoding did: a number that is not finite is never sent.
    if not all(map(math.isfinite, values)):
        raise ValueError("Out of range float values are not allowed in a robot sample")
    return struct.pack(f"<{len(values)}d", *values)


def encode(sample: dict) -> bytes:
    joints = sample["joints"]
    head = {**sample, "joints": list(joints)}
    values = [row[key] for row in joints.values() for key in _JOINT]
    command = sample.get("command")
    if command is not None:
        targets = command["targets"]
        head["command"] = {**command, "targets": [[name, list(row)] for name, row in targets.items()]}
        values += [value for row in targets.values() for value in row.values()]
    return _padded(_JSON(head).encode()) + _values(values)


def line(sample: dict) -> str:
    return PREFIX + base64.b64encode(encode(sample)).decode("ascii")


def body(text: str) -> bytes:
    return base64.b64decode(text[len(PREFIX):].strip(), validate=True)


def head(data: bytes) -> tuple[dict, int]:
    """The head, and where the values start."""
    text, at = _split(data)
    return json.loads(text), at


def positions(data: bytes, names: list, at: int) -> dict:
    values = struct.unpack_from(f"<{len(_JOINT) * len(names)}d", data, at)
    return dict(zip(names, values[::len(_JOINT)], strict=True))


def replace_head(data: bytes, document: dict) -> bytes:
    _, at = _split(data)
    return _padded(_JSON(document).encode()) + data[at:]


def frame(stream: str, data: bytes) -> bytes:
    payload = _padded(stream.encode("ascii")) + data
    return _HEADER.pack(0x424F4D4F, 1, 0, ROBOT_SAMPLE, _HEADER.size, 0, len(payload),
                        0.0, 0xFFFFFFFF, 0) + payload
