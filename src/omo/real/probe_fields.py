"""Look up declared ROS fields without constructing, subscribing to or sending a message."""
from __future__ import annotations

import re
from copy import deepcopy

from .._errors import AdapterError
from ..adapter.manifest import COMMAND_FIELDS
from ..adapter.routes import expand_groups

_JOINT = frozenset((*COMMAND_FIELDS, "name", "id"))
_REFERENCE = re.compile(r"([a-zA-Z]\w*)/(?:msg/)?([A-Z]\w*)")


class _MissingDefinition(AdapterError):
    pass


def _child(declaration):
    match = _REFERENCE.search(declaration)
    return f"{match[1]}/msg/{match[2]}" if match else None


def _fields(get_message, kind, ros1):
    cls = get_message(kind)
    if ros1:
        return dict(zip(cls.__slots__, cls._slot_types))
    return cls.get_fields_and_field_types()


def schema(get_message, kind, ros1):
    """Include referenced rows for both ROS 1 pkg/Row[] and ROS 2 sequence<pkg/msg/Row>."""
    layouts = {}
    todo = [kind]
    while todo and len(layouts) < 24:
        current = todo.pop(0)
        fields = layouts[current] = _fields(get_message, current, ros1)
        for value in fields.values():
            child = _child(value)
            if child and child not in layouts and child not in todo:
                todo.append(child)
    return {"layouts": layouts, "truncated": bool(todo)}


def _paths(spec):
    """Yield a YAML key and a path. Only fields under items address a joint row."""
    fields = spec.get("fields", {})
    items = fields.get("items")
    for key, target in fields.items():
        if isinstance(target, dict):  # fixed effort
            target = target.get("field", key)
        yield "fields." + key, items if key in _JOINT else None, target
    for scope, values in spec.get("constants", {}).items():
        for path in values:
            yield "fields." + path, items if scope == "joints" else None, path
    if "field" in spec:
        parts = spec["field"] if isinstance(spec["field"], list) else [spec["field"]]
        for part in parts:
            yield "field", None, part["field"] if isinstance(part, dict) else part


def _lookup(load, kind, path):
    for key in path.split("."):
        value = load(kind).get(key) if kind else None
        if value is None:
            raise AdapterError(f"no such field: {path}")
        kind = None if _array(value) else _child(value)
    return value


def _array(declaration):
    return "[" in declaration or "sequence<" in declaration


def check_fields(profile, report, get_message, ros1):
    """Check explicit paths and encoder defaults against observed peers, never guessed packages."""
    declared = deepcopy(profile)
    expand_groups(declared)
    peers = {(ep["direction"], ep["name"], p["node"], p.get("source"), p["type"])
             for ep in report["endpoints"] for p in ep.get("observed", [])}
    cache = {}

    def load(kind):
        if kind not in cache:
            try:
                cache[kind] = _fields(get_message, kind, ros1)
            except (ImportError, LookupError, AttributeError, ValueError, OSError, RuntimeError) as exc:
                raise _MissingDefinition(f"cannot verify fields, missing ROS definition for {kind}") from exc
        return cache[kind]

    for group, direction in (("inputs", "read"), ("outputs", "write")):
        for alias, spec in declared["io"].get(group, {}).items():
            kind = spec["type"]
            if (direction, spec["topic"], spec.get("node"), spec.get("source"), kind) not in peers:
                continue  # Missing node/type is already a graph difference.
            for key, items, path in _paths(spec):
                try:
                    parent = kind
                    if items:
                        declaration = _lookup(load, kind, items)
                        parent = _child(declaration)
                        if not parent or not _array(declaration):
                            raise AdapterError(f"{items} is not an array of messages")
                    _lookup(load, parent, path)
                except AdapterError as exc:
                    report["differences"].append(f"io.{group}.{alias}.{key}: {exc}")
                    if isinstance(exc, _MissingDefinition):
                        break
