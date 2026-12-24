"""Resolve generated ROS joint message layouts once, outside the sender loop."""

from __future__ import annotations

import re

from botlab.compat import zip

from .._errors import AdapterError
from .commands import fill_command

_SEQUENCE = re.compile(r"sequence<(\w+)/(?:msg/)?(\w+)(?:,\s*\d+)?>")
_FIXED = re.compile(r"(\w+)/(?:msg/)?(\w+)\[(\d+)\]")


def _row_type(message_type, items):
    """Specialize top-level sequences and fixed arrays of generated messages."""
    if not items or not hasattr(message_type, "get_fields_and_field_types"):
        return None
    try:
        declaration = message_type.get_fields_and_field_types().get(items, "")
        match = _SEQUENCE.fullmatch(declaration) or _FIXED.fullmatch(declaration)
        if not match:
            return None
        from rosidl_runtime_py.utilities import get_message

        row = get_message(f"{match[1]}/msg/{match[2]}")
        return row if hasattr(row, "get_fields_and_field_types") else None
    except (ImportError, AttributeError, TypeError, ValueError, KeyError):
        return None


def _assign(message, values):
    # A fresh generated message already owns its nested header and time fields.
    for key, value in values.items():
        if isinstance(value, dict):
            _assign(getattr(message, key), value)
        else:
            setattr(message, key, value)


def make_command_builder(message_type, fields, *, reuse_rows=False):
    """Use generated constructors and public setters for flat joint rows.

    Only the single-owner ROS writer may share unchanged joint objects across
    snapshots. Never mutate a message or a row that has already been handed off.
    """
    items = (fields or {}).get("items")
    row = _row_type(message_type, items)
    columns = ("name", "id", "position", "velocity", "effort", "kp", "kd")
    if row is None or not {fields[key] for key in columns if key in fields} <= row.get_fields_and_field_types().keys():
        return lambda values: fill_command(message_type(), values)

    fixed = _FIXED.fullmatch(message_type.get_fields_and_field_types()[items])
    previous = ()

    def build(values):
        nonlocal previous
        try:
            message = message_type()
            _assign(message, {key: value for key, value in values.items() if key != items})
            entries = values[items]
            if fixed and len(entries) != int(fixed[3]):
                raise ValueError(f"{items}: expected {fixed[3]} items")
            if reuse_rows and len(previous) == len(entries):
                rows = [prior if entry == old else row(**entry)
                        for entry, (old, prior) in zip(entries, previous, strict=True)]
            else:
                rows = [row(**entry) for entry in entries]
            setattr(message, items, rows)
            if reuse_rows:
                previous = tuple((entry.copy(), item) for entry, item in zip(entries, rows, strict=True))
            return message
        except Exception as exc:
            raise AdapterError(f"cannot populate ROS joint command: {exc}") from exc

    return build


def _reader(prototype, skip=None):
    """Compile scalar and nested fields. Other arrays need the ROS converter."""
    scalars, children = [], []
    for name in prototype.get_fields_and_field_types():
        if name == skip:
            continue
        value = getattr(prototype, name)
        if type(value) in (str, int, float, bool):
            scalars.append(name)
        elif hasattr(value, "get_fields_and_field_types"):
            child = _reader(value)
            if child is None:
                return None
            children.append((name, child))
        else:
            return None

    def read(message):
        result = {key: getattr(message, key) for key in scalars}
        for key, child in children:
            result[key] = child(getattr(message, key))
        return result

    return read


def make_state_reader(message_type, fields, convert):
    """Keep all fields and vendor order without reflecting on each joint per tick."""
    items = (fields or {}).get("items")
    row = _row_type(message_type, items)
    if row is None:
        return convert
    read_header = _reader(message_type(), skip=items)
    read_joint = _reader(row())
    if read_header is None or read_joint is None:
        return convert

    def read(message):
        try:
            result = read_header(message)
            result[items] = [read_joint(item) for item in getattr(message, items)]
            return result
        except Exception as exc:
            raise AdapterError(f"cannot read ROS joint state: {exc}") from exc

    return read
