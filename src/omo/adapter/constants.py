"""Compile constant writes and vendor-defined unused rows for a mapped packet."""

from __future__ import annotations

import math
import re

_HEADER = {"stamp", "sequence", "frame_id", "meas_stamp"}
_PATH = re.compile(r"[a-zA-Z][a-zA-Z0-9_]*(?:\.[a-zA-Z][a-zA-Z0-9_]*)*")
_MAX_SLOTS = 4096
_MAX_VALUES = 65536


def _reserve(tree, path):
    """Reserve a field once, rejecting both exact and parent/child collisions."""
    if (not isinstance(path, str) or len(path) > 512 or path.count(".") >= 24
            or not _PATH.fullmatch(path)):
        raise ValueError(f"invalid constant field path {path!r}")
    *parents, name = path.split(".")
    for key in parents:
        tree = tree.setdefault(key, {})
        if tree is None:
            raise ValueError(f"conflicting output constant at {path}")
    if name in tree:
        raise ValueError(f"conflicting output constant at {path}")
    tree[name] = None
    return parents, name


def _scalar(value):
    return type(value) in (bool, int, str) or (type(value) is float and math.isfinite(value))


def _fill(packet, actions):
    for parents, name, value in actions:
        target = packet
        for part in parents:
            target = target.setdefault(part, {})
            if not isinstance(target, dict):
                raise ValueError(f"conflicting packet field {part!r}")
        if name in target:
            raise ValueError(f"conflicting packet field {name!r}")
        target[name] = value.copy() if isinstance(value, list) else value
    return packet


def _at(tree, parts):
    for key in parts:
        tree = tree.get(key) if isinstance(tree, dict) else None
    return tree


def _check_unused(spec, fields, constants, unused):
    if not isinstance(unused, dict) or not unused:
        raise ValueError("unused slots require a complete vendor-defined unused row")
    for path in (*fields.values(), *constants):
        if path not in unused:
            raise ValueError(f"unused row missing field {path!r}")
    selectors = spec.get("selectors", ())
    for kind, path in fields.items():
        value = unused[path]
        if kind == "id":
            # A missing ID in a mixed mapping takes the ROS default zero.
            if type(value) is not int or any(s.get("id", 0) == value for s in selectors):
                raise ValueError("unused row has invalid or active id")
        elif kind == "name":
            if not isinstance(value, str) or any(
                s.get("name", key) == value for s, key in zip(selectors, spec["joints"])
            ):
                raise ValueError("unused row has invalid or active name")
        elif type(value) not in (int, float):
            raise ValueError(f"unused row requires numeric field {path!r}")


def _array_writer(spec, constants, unused, compile_writes):
    path = spec["fields"]["items"]
    *parents, name = path.split(".")
    fields = {k: v for k, v in spec["fields"].items() if k not in _HEADER and k != "items"}
    count = len(spec["joints"])
    gaps = spec.get("unused", [])
    if not isinstance(gaps, list) or ("unused" in spec and not gaps):
        raise ValueError(f"{path}: invalid unused slot indices")
    size = count + len(gaps)
    if (not count or size > _MAX_SLOTS or any(type(i) is not int or not 0 <= i < size for i in gaps)
            or gaps != sorted(set(gaps))):
        raise ValueError(f"{path}: invalid unused slot indices")
    active = compile_writes(fields.values(), [constants], count)
    layout, name_path = (), ()
    if gaps:
        _check_unused(spec, fields, constants, unused)
        padding = compile_writes((), [unused], len(gaps))
        reserved = set(gaps)
        layout = tuple(i in reserved for i in range(size))
        if "name" in fields:
            name_path, stop_name = fields["name"].split("."), unused[fields["name"]]

    def write(packet):
        target = _at(packet, parents)
        rows = target.get(name) if isinstance(target, dict) else None
        if not isinstance(rows, list) or len(rows) != count:
            raise ValueError(f"{path}: expected {count} compact output items")
        for row in rows:
            if not isinstance(row, dict):
                raise ValueError(f"{path}: expected a mapped output item")
            # Legacy vendor names can differ from the logical joint names.
            if name_path and _at(row, name_path) == stop_name:
                raise ValueError(f"{path}: unused name conflicts with active output")
            _fill(row, active)
        if layout:
            source = iter(rows)
            target[name] = [_fill({}, padding) if gap else next(source) for gap in layout]

    return write


def compile_constants(bindings, unused=None):
    """Return an in-place writer. Routing has already ordered the active rows."""
    budget = _MAX_VALUES

    def compile_writes(dynamic, groups, count):
        nonlocal budget
        tree, actions = {}, []
        for path in dynamic:
            _reserve(tree, path)
        for group in groups:
            for path, value in group.items():
                parents, key = _reserve(tree, path)
                budget -= count * (len(value) if isinstance(value, list) else 1)
                if budget < 0:
                    raise ValueError("too many expanded output constants")
                if isinstance(value, list):
                    if not value or not all(map(_scalar, value)):
                        raise ValueError(f"{path}: expected a non-empty array of finite scalars")
                    value = value.copy()
                elif not _scalar(value):
                    raise ValueError(f"{path}: expected a finite scalar")
                actions.append((parents, key, value))
        return actions

    roots, groups, writers = set(), [], []
    for spec in bindings:
        fields = spec["fields"]
        constants = spec.get("constants", {})
        if (not isinstance(constants, dict) or constants.keys() - {"packet", "joints"}
                or any(not isinstance(g, dict) or not g for g in constants.values())):
            raise ValueError("expected packet or joints constants mapping")
        roots.update(v for k, v in fields.items() if "items" not in fields or k in _HEADER or k == "items")
        if "packet" in constants:
            groups.append(constants["packet"])
        if "joints" in constants or "unused" in spec:
            if "items" not in fields:
                raise ValueError("joint constants and unused slots require fields.items")
            writers.append(_array_writer(spec, constants.get("joints", {}), unused, compile_writes))
    actions = compile_writes(roots, groups, 1)

    def apply(packet):
        if not isinstance(packet, dict):
            raise ValueError("expected output packet mapping")
        _fill(packet, actions)
        for write in writers:
            write(packet)

    return apply
