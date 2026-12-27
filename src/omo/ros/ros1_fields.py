"""Convert generated ROS 1 messages to and from the shared device field mappings."""

from __future__ import annotations

import math
import re

from botlab.compat import cache, zip

from .._errors import AdapterError

_TYPE = re.compile(r"([A-Za-z][A-Za-z0-9_]*)/(?:(msg|srv)/)?([A-Za-z][A-Za-z0-9_]*)")
_FLOAT32_MAX = 3.4028234663852886e38
_INTEGERS = {
    f"{prefix}int{bits}": (0, 2**bits) if prefix else (-(2 ** (bits - 1)), 2 ** (bits - 1))
    for bits in (8, 16, 32, 64) for prefix in ("", "u")
}
_INTEGERS.update(byte=_INTEGERS["int8"], char=_INTEGERS["uint8"])


def _resolve(kind, category):
    match = _TYPE.fullmatch(kind) if isinstance(kind, str) else None
    if not match or match[2] not in (None, category):
        raise AdapterError(f"expected a ROS 1 package/{category}/Type, got {kind!r}")
    try:
        if category == "msg":
            from roslib.message import get_message_class as resolve
        else:
            from roslib.message import get_service_class as resolve
        cls = resolve(f"{match[1]}/{match[3]}")
    except (ImportError, AttributeError, ValueError, OSError) as exc:
        raise AdapterError(f"cannot load ROS 1 {category} {kind}: {exc}") from exc
    if cls is None:
        raise AdapterError(f"cannot load ROS 1 {category} {kind} in this workspace. Set OMO_ROS_SETUP "
                           "to the setup.bash of a workspace that defines it, or install again with "
                           "install_board.py --ros-setup <setup.bash>")
    return cls


def get_message(kind):
    return _resolve(kind, "msg")


def get_service(kind):
    return _resolve(kind, "srv")


def _read(value, kind=None):
    if type(value) in (str, float, int, bool):
        return value
    if isinstance(value, (list, tuple)):
        return [_read(item, kind) for item in value]
    if isinstance(value, (bytes, bytearray)):
        return list(value)
    # genpy timestamps expose message metadata too. The field declaration
    # distinguishes them from a vendor message with its own secs/nsecs fields.
    if kind in ("time", "duration"):
        return {"sec": value.secs, "nanosec": value.nsecs}
    return {name: _read(getattr(value, name), field)
            for name, (field, _) in _layout(type(value)).items()}


def message_to_dict(message):
    """Keep the vendor field order and normalize ROS 1 arrays and timestamps."""
    try:
        return _read(message)
    except (AttributeError, TypeError, ValueError) as exc:
        raise AdapterError(f"cannot read ROS 1 message: {exc}") from exc


@cache
def _layout(cls):
    fields = {}
    for key, declaration in zip(cls.__slots__, cls._slot_types, strict=True):
        kind, bracket, count = declaration.partition("[")
        fields[key] = kind, (count.rstrip("]") if bracket else None)
    return fields


@cache
def _element_class(cls, kind):
    if kind in ("time", "duration"):
        import genpy

        return genpy.Time if kind == "time" else genpy.Duration
    if kind == "Header":
        kind = "std_msgs/Header"
    elif "/" not in kind:
        kind = f"{cls._type.split('/')[0]}/{kind}"
    return get_message(kind)


def _value(cls, kind, value, current=None):
    # ROS 1 generated setters defer validation until serialization. Reject a
    # malformed command here, before the sender hands it off to the publisher.
    if kind in _INTEGERS:
        lower, upper = _INTEGERS[kind]
        if type(value) is int and lower <= value < upper:
            return value
    elif kind in ("float32", "float64"):
        if type(value) in (int, float) and math.isfinite(value):
            if kind == "float64" or abs(value) <= _FLOAT32_MAX:
                return float(value)
    elif kind in ("bool", "string"):
        if type(value) is (bool if kind == "bool" else str):
            return value
    elif isinstance(value, dict):
        if current is None:
            current = _element_class(cls, kind)()
        if kind not in ("time", "duration"):
            return _fill(current, value)
        sec, ns = value.get("sec"), value.get("nanosec")
        lower, upper = _INTEGERS["uint32" if kind == "time" else "int32"]
        if (len(value) == 2 and type(sec) is int and lower <= sec < upper
                and type(ns) is int and 0 <= ns < 10**9):
            current.secs, current.nsecs = sec, ns
            return current
    raise ValueError(f"expected {kind}")


def _fill(message, values):
    cls = type(message)
    layout = _layout(cls)
    if not isinstance(values, dict):
        raise TypeError("expected a field mapping")
    for key, value in values.items():
        if key not in layout:
            raise ValueError(f"unknown field {key!r} on {cls.__name__}")
        kind, count = layout[key]
        try:
            if count is None:
                result = _value(cls, kind, value, getattr(message, key))
            else:
                if not isinstance(value, (list, tuple)) or (count and len(value) != int(count)):
                    raise ValueError(f"expected {kind}[{count}]")
                result = [_value(cls, kind, item) for item in value]
                if kind in ("uint8", "char"):
                    result = bytes(result)
            setattr(message, key, result)
        except (ValueError, TypeError, OverflowError) as exc:
            raise ValueError(f"{key}: {exc}") from exc
    return message


def build_message(cls, values):
    """Populate a new message or service request, retaining omitted generated defaults."""
    try:
        return _fill(cls(), values)
    except (ImportError, AttributeError, TypeError, ValueError, OverflowError) as exc:
        raise AdapterError(f"cannot populate ROS 1 message: {exc}") from exc


@cache
def _wire_layout(cls):
    """Describe each generated slot in serialization order, before starting any I/O."""
    fields = []
    for name, (kind, count) in _layout(cls).items():
        if kind in ("time", "duration"):
            word = "uint32" if kind == "time" else "int32"
            nested = (("sec", word, None, None), ("nanosec", word, None, None))
        elif kind in _INTEGERS or kind in ("bool", "string", "float32", "float64"):
            nested = None
        else:
            nested = _wire_layout(_element_class(cls, kind))
        # None is a scalar, -1 is a length-prefixed array, 0+ is a fixed extent.
        length = None if count is None else int(count) if count else -1
        fields.append((name, kind, length, nested))
    return tuple(fields)


def message_schema(kind):
    """TCPROS handshake metadata and a type-independent native wire layout."""
    cls = get_message(kind)
    try:
        return cls._type, cls._md5sum, cls._full_text, _wire_layout(cls)
    except (AttributeError, TypeError, ValueError, RecursionError) as exc:
        raise AdapterError(f"invalid generated ROS 1 message {kind}: {exc}") from exc
