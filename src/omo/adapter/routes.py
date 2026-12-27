"""Resolve project joint selectors before transport discovery, never in the control loop."""
from __future__ import annotations

import re
from copy import deepcopy

from .._errors import ManifestError
from ..encoders import resolve
from .manifest import COMMAND_FIELDS, _require, _text

# Shared selectors are expanded to these same qualified routes before binding.
_ROUTE = re.compile(
    r"(?P<alias>[a-zA-Z_][a-zA-Z0-9_-]*)\.joints\["
    r"(?:(?P<index>[0-9]+)|id=(?P<id>[0-9]+)|name=(?P<name>[^\[\]\r\n]+))\]"
)
_UNUSED = re.compile(r"([a-zA-Z_][a-zA-Z0-9_-]*)\.joints\[([0-9]{1,4})(?::([0-9]{1,4}))?\]")
_MAX_SLOTS = 4096


def _output_fields(spec, path):
    """Separate constant leaves before flattening the two field scopes."""
    _require("constants" not in spec, path, "unknown field 'constants', use fields.<path>.constant")
    if "encoder" in spec:
        try:
            codec = resolve(spec["encoder"])
        except ValueError as exc:
            raise ManifestError(f"{path}.encoder: {exc}") from exc
        _require(spec.get("type") == codec.message_type, path + ".encoder", f"requires type {codec.message_type}")
        if "fields" not in spec and hasattr(codec, "fields"):
            spec["fields"] = deepcopy(codec.fields)
    fields = spec.get("fields")
    if not isinstance(fields, dict):
        return
    for scope, group in (("packet", fields), ("joints", fields.get("joints"))):
        if not isinstance(group, dict):
            continue
        for key, value in list(group.items()):
            # Effort remains a numeric command column even when fixed at zero.
            if not isinstance(value, dict) or key == "effort" or (scope == "packet" and key == "joints"):
                continue
            field = f"{path}.fields.{'joints.' if scope == 'joints' else ''}{key}"
            _require(value.keys() == {"constant"}, field, "expected {constant: value}")
            _require(key not in (*COMMAND_FIELDS, "items", "id", "name"), field,
                     "constant cannot replace a joint mapping")
            spec.setdefault("constants", {}).setdefault(scope, {})[key] = value["constant"]
            del group[key]


def expand_groups(document):
    """Lower fields.joints and fields.imu to the existing logical field layouts."""
    io = document.get("io") if isinstance(document, dict) else None
    if not isinstance(io, dict):
        return
    for group in ("inputs", "outputs"):
        specs = io.get(group)
        if not isinstance(specs, dict):
            continue
        for alias, original in list(specs.items()):
            if not isinstance(original, dict) or not isinstance(alias, str):
                continue
            # YAML anchors may share dictionaries between endpoints.
            spec = specs[alias] = deepcopy(original)
            if group == "outputs":
                _output_fields(spec, f"io.outputs.{alias}")
            fields = spec.get("fields")
            if not isinstance(fields, dict):
                continue
            path = f"io.{group}.{alias}.fields"
            nested = "joints" in fields
            if nested:
                joints = fields.pop("joints")
                _require(isinstance(joints, dict) and joints, path + ".joints", "expected joint fields")
                _require(not (fields.keys() & joints.keys()), path, "duplicate joint fields")
                fields.update(joints)
                if group == "inputs":
                    _require(spec.get("role", "joint_state") == "joint_state" and "sensor" not in spec,
                             path, "incompatible joint role")
                    spec["role"] = "joint_state"
            if group != "inputs" or "imu" not in fields:
                continue
            imu = fields.pop("imu")
            _require(isinstance(imu, dict) and imu, path + ".imu", "expected IMU fields")
            stamp = {key: fields[key] for key in ("stamp", "publish_stamp") if key in fields}
            if not nested and fields.keys() == stamp.keys():
                _require(spec.get("role", "imu") == "imu" and "sensor" not in spec,
                         path, "incompatible IMU role")
                spec.update(role="imu", fields={**stamp, **imu})
                continue
            key = alias + "_imu"
            _require(key not in specs, path, f"IMU binding conflicts with {key}")
            # Preserve the physical publisher exactly, including the absence of a node.
            ep = {k: deepcopy(spec[k]) for k in ("node", "source", "type", "topic", "qos") if k in spec}
            specs[key] = dict(ep, role="imu", fields={**stamp, **imu})
            clocks = io.get("clocks")
            if isinstance(clocks, dict) and alias in clocks:
                clocks.setdefault(key, clocks[alias])


def _joint_arrays(specs):
    return {alias: spec for alias, spec in specs.items()
            if "joint" not in spec and "sensor" not in spec and spec.get("role") != "imu"}


def _expand_shared(io, source):
    """Resolve bare joints[...] once, including fields supplied by an encoder."""
    # Read-only projects have no output to bind. Count array aliases, not
    # physical topics: a single message can contain multiple joint arrays.
    candidates = {direction: _joint_arrays(io[direction + "s"])
                  for direction in ("input", "output") if direction + "s" in io}
    expanded = dict(source)
    for key, value in source.items():
        path = f"io.vendor_map.{key}"
        if key != "$unused" and isinstance(value, dict) and value.keys() == {"name"}:
            # A literal vendor name can itself look like a shared selector.
            _require(_text(value["name"]), path, "expected a literal vendor name")
            expanded[key] = value["name"]
            continue
        multiple = key == "$unused" and isinstance(value, list)
        if multiple:
            _require(value and all(isinstance(v, str) and v.startswith("joints[") for v in value),
                     path, "expected a non-empty list of shared joints[...] paths")
        elif not isinstance(value, str) or not value.startswith("joints["):
            continue
        routes = {}
        for direction, arrays in candidates.items():
            _require(len(arrays) == 1, path,
                     f"shared selector requires one joint array in io.{direction}s, found {len(arrays)}. "
                     f"Specify the {direction} alias explicitly")
            prefix = next(iter(arrays)) + "."
            routes[direction] = [prefix + v for v in value] if multiple else prefix + value
        expanded[key] = routes
    return expanded


def _parse(value, path):
    match = _ROUTE.fullmatch(value) if isinstance(value, str) else None
    _require(match, path, "expected alias.joints[index], alias.joints[id=N] or alias.joints[name=X]")
    kind = match.lastgroup
    token = match[kind]
    if kind == "name":
        _require(token.strip() == token, path, "expected a non-empty name without surrounding whitespace")
    else:
        _require(len(token) <= 19 and int(token) < 2**63, path, f"{kind} out of range")
        token = int(token)
    return match["alias"], {kind: token}


def _unused(io, declaration):
    """Keep physical holes on the relevant array, never in the project joint table."""
    path = "io.vendor_map.$unused"
    _require(isinstance(declaration, dict) and declaration and declaration.keys() <= {"input", "output"},
             path, "expected input and/or output")
    for direction, routes in declaration.items():
        where = f"{path}.{direction}"
        arrays = _joint_arrays(io.get(direction + "s", {}))
        occupied = {}
        routes = routes if isinstance(routes, list) else [routes]
        _require(routes, where, "expected at least one unused range")
        for route in routes:
            match = isinstance(route, str) and _UNUSED.fullmatch(route)
            _require(match, where, "expected alias.joints[index] or alias.joints[start:stop]")
            alias, start, stop = match.groups()
            _require(alias in arrays, where, f"{alias!r} must identify a joint array in io.{direction}s")
            start = int(start)
            end = int(stop) if stop else start + 1
            _require(start < end <= _MAX_SLOTS, where, f"invalid unused range {route!r}")
            slots = occupied.setdefault(alias, set())
            _require(slots.isdisjoint(range(start, end)), where, f"overlapping unused slots for {alias}")
            slots.update(range(start, end))
        for alias, slots in occupied.items():
            arrays[alias]["unused"] = sorted(slots)


def _active(count, unused):
    """Return the first count physical indices available for joint rows."""
    reserved = set(unused)
    return [i for i in range(count + len(reserved)) if i not in reserved][:count]


def _ordered(names, selectors, given, path, unused):
    """Reserve holes and explicit destinations before placing named or ID rows."""
    fixed = {sel["index"]: key for key, sel in selectors.items() if "index" in sel}
    active = _active(len(names), unused)
    _require(fixed.keys() <= set(active), path, "output index would leave an unmapped slot")
    if given:
        _require(all(fixed.get(i, key) == key for i, key in zip(active, names)), path,
                 "output index conflicts with explicit joints order")
        return names
    remaining = iter(k for k in names if "index" not in selectors[k])
    return [fixed[i] if i in fixed else next(remaining) for i in active]


def _bind(spec, selections, direction, path):
    fields = spec.setdefault("fields", {})
    if direction == "input" and spec["type"] == "sensor_msgs/msg/JointState" and not fields:
        fields.update(name="name", stamp="header.stamp", position="position",
                      velocity="velocity", effort="effort")
        spec.setdefault("units", dict(position="rad", velocity="rad/s", effort="Nm"))
    keys = list(selections)
    given = "joints" in spec
    if given:
        keys = spec["joints"]
        _require(isinstance(keys, list) and all(isinstance(k, str) for k in keys)
                 and len(keys) == len(selections) and set(keys) == selections.keys(),
                 path, "joints list conflicts with vendor_map")
    unused = spec.get("unused", ())
    active = _active(len(keys), unused) if direction == "input" and given else None
    seen = set()
    for i, key in enumerate(keys):
        selector = selections[key]
        kind, value = next(iter(selector.items()))
        _require((kind, value) not in seen, path, f"duplicate {kind} selector {value!r}")
        seen.add((kind, value))
        if kind in ("id", "name"):
            fields.setdefault(kind, kind)
        if kind == "index":
            _require(value not in unused, path, f"index {value} conflicts with $unused.{direction}")
            if active is not None:
                _require(value == active[i], path, "input index conflicts with explicit joints order")
    if direction == "output":
        keys = _ordered(keys, selections, given, path, unused)
        if "name" in fields:
            names = {selections[key].get("name", key) for key in keys}
            _require(len(names) == len(keys), path, "duplicate output joint name")
        if "id" in fields and any("id" not in sel for sel in selections.values()):
            _require("items" in fields, path,
                     "parallel ID array requires an explicit ID for every output")
            _require(("id", 0) not in seen, path, "ID 0 conflicts with unassigned output IDs")
    if "id" in fields:
        _require(any("id" in sel for sel in selections.values()), path, "id needs an [id=N] selector")
    for key in ("id", "name"):
        if key in fields:
            _require(all(fields[key] != fields.get(col) for col in ("position", "velocity", "effort")
                         if col in fields), path, f"{key} cannot also be a measurement")
    if "id" in fields and "name" in fields:
        _require(fields["id"] != fields["name"], path, "id and name must use different paths")
    spec["joints"] = keys
    spec["selectors"] = [selections[k] for k in keys]


def _default_input(spec, alias, vendor):
    """Select the remaining raw rows when only $unused was declared."""
    keys = spec.get("joints", list(vendor))
    path = f"io.inputs.{alias}"
    _require(isinstance(keys, list) and keys and all(isinstance(k, str) and k in vendor for k in keys),
             path, "expected project joints")
    fields = spec.get("fields", {})
    if "name" in fields or (not fields and spec["type"] == "sensor_msgs/msg/JointState"):
        selected = {k: {"name": vendor[k]} for k in keys}
    else:
        selected = {k: {"index": i} for k, i in zip(keys, _active(len(keys), spec["unused"]))}
    _bind(spec, selected, "input", path)


def _direction(io, vendor, routes, direction):
    group = direction + "s"
    specs = io.get(group, {})
    arrays = _joint_arrays(specs)
    for name, (alias, _) in routes.items():
        _require(alias in arrays, f"io.vendor_map.{name}.{direction}",
                 f"{alias!r} must identify a joint array in io.{group}")
    if routes:
        chosen = {alias: {} for alias in arrays}
        implicit = [k for k, spec in arrays.items() if "joints" not in spec]
        for name, wire in vendor.items():
            bound = [k for k, spec in arrays.items()
                     if isinstance(spec.get("joints"), list) and name in spec["joints"]]
            if name in routes:
                alias, selector = routes[name]
                _require(not bound or bound == [alias], f"io.vendor_map.{name}.{direction}",
                         "route conflicts with explicit joint selection")
                chosen[alias][name] = selector
            else:
                if not bound and not any(s.get("joint") == name for s in specs.values()):
                    _require(len(implicit) == 1, f"io.vendor_map.{name}.{direction}",
                             "ambiguous or missing array, specify a path")
                    bound = implicit
                for alias in bound:
                    chosen[alias][name] = {"name": wire}
        for alias, spec in arrays.items():
            selected = chosen[alias]
            path = f"io.{group}.{alias}"
            _require(selected, path, "no project joints assigned to this array")
            if any(k in routes for k in selected):
                _bind(spec, selected, direction, path)
            elif "joints" not in spec:
                spec["joints"] = list(selected)
    for alias, spec in specs.items():
        if "id" in spec.get("fields", {}):
            _require("selectors" in spec, f"io.{group}.{alias}.fields.id",
                     "expected an [id=N] selector in io.vendor_map")


def _check_sources(specs):
    """Resolve all selectors for a physical array together, including name/index collisions."""
    owners = {}
    for alias, spec in specs.items():
        if "sensor" in spec or spec.get("role") == "imu":
            continue
        fields = spec.get("fields", {})
        columns = ("position", "velocity", "effort")
        paths = [fields.get(col) for col in columns]
        if "items" in fields:
            paths = [fields["items"]]
        elif not fields and spec["type"] == "sensor_msgs/msg/JointState":
            paths = columns
        for field in paths:
            if not isinstance(field, str):
                continue  # Field types are validated by normalize_inputs.
            other = owners.setdefault((spec["topic"], field), alias)
            if other != alias and ("selectors" in spec or "selectors" in specs[other]):
                _require(False, f"io.inputs.{alias}", f"select the shared array under one alias ({other})")


def compile_routes(io, names, original):
    """Preserve the canonical name table used by calibration and sample handling."""
    source = io.pop("vendor_map", {})
    _require("$unused" not in names, "io.vendor_map", "$unused is reserved for unused slots")
    _require(isinstance(source, dict) and set(source) <= {*names, "$unused"}, "io.vendor_map",
             "expected project joint names mapped to vendor names or paths")
    source = _expand_shared(io, source)
    if "$unused" in source:
        _unused(io, source["$unused"])
    routes = {"input": {}, "output": {}}
    vendor = {}
    for name in names:
        raw = source.get(name, name)
        path = f"io.vendor_map.{name}"
        if isinstance(raw, dict):
            _require(raw and raw.keys() <= routes.keys(), path, "expected input and/or output")
            for direction, value in raw.items():
                routes[direction][name] = _parse(value, f"{path}.{direction}")
            # Raw array identities never become keys in the measured joint table.
            vendor[name] = name
        else:
            _require(_text(raw) and raw.strip() == raw, path, "expected a non-empty vendor name")
            vendor[name] = raw
    _require(len(set(vendor.values())) == len(names), "io.vendor_map",
             "duplicate vendor joint after name expansion")
    for direction, selections in routes.items():
        _direction(io, vendor, selections, direction)
        group = direction + "s"
        for alias, binding in original.get(group, {}).items():
            spec = io[group][alias]
            if "encoder" in binding:
                if "joint" not in binding and "joints" not in binding:
                    _require("selectors" in spec, f"io.outputs.{alias}",
                             "encoder requires explicit joints order or io.vendor_map output routes")
                # Include the inactive row in inspection and the device fingerprint.
                padding = getattr(resolve(binding["encoder"]), "unused", None)
                if padding is not None:
                    spec["padding"] = deepcopy(padding)
            # Grouped shorthand still means a name lookup. Flat legacy arrays
            # without a name field keep their positional semantics.
            if ("joints" in binding.get("fields", {}) and "selectors" not in spec
                    and "joint" not in binding and "joints" not in binding):
                if any(isinstance(source.get(key), str) for key in spec.get("joints", names)):
                    spec["fields"].setdefault("name", "name")
            if direction == "input" and "unused" in spec and "selectors" not in spec:
                _default_input(spec, alias, vendor)
        if direction == "input" and any("selectors" in spec for spec in io[group].values()):
            _check_sources(io[group])
    return vendor
