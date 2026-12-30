"""Map project joints to ROS packets, independently of feedback order."""

from __future__ import annotations

import re

from .._errors import AdapterError, ManifestError
from ..adapter.constants import compile_constants
from ..adapter.manifest import COMMAND_FIELDS, resolve_effort, sends_feedforward
from ..encoders import resolve
from .commands import _HEADER, _SI, _check_paths, _header, _mapping, _pack_rows, _put

_ID = re.compile(r"[a-zA-Z_][a-zA-Z0-9_-]*")
_ENDPOINT = ("node", "source", "topic", "type", "qos")
_KEYS = {*_ENDPOINT, "joint", "joints", "fields", "units", "selectors",
         "constants", "encoder", "unused", "padding"}


def _require(ok, key, problem):
    if not ok:
        path = f"io.outputs.{key}" if key else "io.outputs"
        raise ManifestError(f"{path}: {problem}")


def _packet_fields(role, bindings):
    """One shared header. Distinct bindings must own disjoint payload paths."""
    header, paths = {}, []
    for spec in bindings.values():
        fields = spec["fields"]
        for key, path in fields.items():
            if key in _HEADER:
                _require(header.setdefault(key, path) == path, role, f"conflicting shared {key} paths")
            elif "items" not in fields or key == "items":
                # Inside an item array paths are relative to its element.
                paths.append(path)
    try:
        _check_paths([*header.values(), *paths], mapped=True)
    except AdapterError as exc:
        raise ManifestError(f"io.outputs.{role}: {exc}") from exc
    return header


def output_endpoints(io):
    """Return one entry per publisher, in first declaration order."""
    if "outputs" not in io:
        spec = io.get("joint_command")
        qos = (io.get("qos") or {}).get("joint_command")
        return {"joint_command": None if spec is None else {**spec, "qos": qos}}

    endpoints, by_topic = {}, {}
    for alias, spec in io["outputs"].items():
        role = by_topic.setdefault(spec["topic"], f"outputs.{alias}")
        source = {k: spec[k] for k in _ENDPOINT if k in spec}
        ep = endpoints.setdefault(role, {**source, "bindings": {}})
        _require(all(ep.get(k) == source.get(k) for k in _ENDPOINT), alias, "conflicting shared topic")
        ep["bindings"][alias] = spec
    for ep in endpoints.values():
        bindings = ep["bindings"]
        first = next(iter(bindings))
        ep["fields"] = (bindings[first]["fields"] if len(bindings) == 1
                        else _packet_fields(first, bindings))
    return endpoints


def _packet_transform(ep):
    """Compile once per physical topic, after combining all joint bindings."""
    bindings = tuple(ep["bindings"].values())
    codec = padding = None
    for spec in bindings:
        if "encoder" in spec:
            if codec is not None:
                raise ValueError("only one encoder per topic")
            codec = resolve(spec["encoder"])
            padding = spec.get("padding")
            if ep["type"] != codec.message_type:
                raise ValueError(f"encoder requires type {codec.message_type}")
    if codec is not None:
        # The periodic writer refreshes these after staging. A checksum over
        # such a packet would be invalid on the very first publish.
        if ep["fields"].keys() & {"stamp", "sequence", "meas_stamp"}:
            raise ValueError("encoder cannot cover headers refreshed at publish time")
        codec.validate(bindings)
    if codec is None and not any("constants" in spec or "unused" in spec for spec in bindings):
        return None
    apply = compile_constants(bindings, unused=padding)

    def transform(packet):
        apply(packet)
        if codec is not None:
            codec.encode(packet)

    return transform


def normalize_outputs(document):
    """Resolve output selectors and validate every wire layout before ROS discovery."""
    from .graph import _endpoint

    io = document.get("io")
    if not isinstance(io, dict) or "outputs" not in io:
        return
    specs = io["outputs"]
    _require(isinstance(specs, dict) and specs, "", "expected named outputs")
    _require(io.get("joint_command") is None, "", "cannot combine outputs with joint_command")
    layout = document.get("joints")
    names = layout.get("canonical_order") if isinstance(layout, dict) else None
    _require(isinstance(names, list) and names and all(isinstance(n, str) and n for n in names)
             and len(set(names)) == len(names), "", "expected unique project joint names")
    qos = io.setdefault("qos", {})
    _require(isinstance(qos, dict), "", "expected io.qos mapping")
    covered = {name: set() for name in names}
    columns = set()
    for alias, spec in specs.items():
        _require(isinstance(alias, str) and _ID.fullmatch(alias) and isinstance(spec, dict),
                 alias, "expected a named ROS binding")
        _require(not spec.keys() - _KEYS, alias, f"unknown keys {list(spec.keys() - _KEYS)}")
        _require({"topic", "type", "fields"} <= spec.keys() and ("node" in spec or "source" in spec),
                 alias, "missing node or source, topic, type or fields")
        fields = spec["fields"]
        _require(isinstance(fields, dict), alias, "expected fields mapping")
        if "joint" in spec:
            _require("joints" not in spec and "items" not in fields, alias, "ambiguous scalar joint binding")
            selected = [spec["joint"]]
        else:
            selected = spec.setdefault("joints", list(names))
        _require(isinstance(selected, list) and selected and all(n in names for n in selected),
                 alias, "unknown or empty project joint selection")
        numeric = fields.keys() & set(COMMAND_FIELDS)
        _require(len(set(selected)) == len(selected), alias, "duplicate joint assignment")
        for name in selected:
            _require(covered[name].isdisjoint(numeric), alias, f"duplicate joint assignment for {name}")
            covered[name].update(numeric)
        columns.update(fields)
        resolve_effort(spec, f"io.outputs.{alias}")
        history = spec.setdefault("qos", qos.get("joint_command"))
        try:
            _endpoint(f"outputs.{alias}", spec, history, [])
        except AdapterError as exc:
            raise ManifestError(str(exc)) from exc
        try:
            _mapping(spec, mapped=True)
        except AdapterError as exc:
            raise ManifestError(f"io.outputs.{alias}: {exc}") from exc
        _require(history is None or history["durability"] == "volatile", alias,
                 "command history must be volatile")
    missing = [n for n in names if not covered[n]]
    _require(not missing, "", f"missing project joints {', '.join(missing)}")

    if columns.intersection(COMMAND_FIELDS) == {"effort"}:
        for alias, spec in specs.items():
            _require(sends_feedforward(spec), alias, "direct torque requires a dynamic effort field")
    endpoints = output_endpoints(io)
    for role, ep in endpoints.items():
        try:
            _packet_transform(ep)
        except ValueError as exc:
            raise ManifestError(f"io.{role}: {exc}") from exc
    # The supervisor, replay and approval code operate on one logical command.
    # Physical topic names and message schemas come only from output_endpoints.
    units = {k: v for k, v in _SI.items() if k in columns}
    io["joint_command"] = {
        "topic": ", ".join(ep["topic"] for ep in endpoints.values()),
        "fields": {key: key for key in ("name", *units) if key in columns},
        "units": units,
    }
    histories = [ep["qos"] for ep in endpoints.values()]
    qos["joint_command"] = histories[0] if all(histories) else None


class _Part:
    """One resolved output binding shared by Python, native control and damping."""

    def __init__(self, spec):
        fields, self.columns, self.factors = _mapping(spec, mapped=True)
        self.fields = dict(fields)
        self.scalar = "joint" in spec
        self.keys = (spec["joint"],) if self.scalar else tuple(spec["joints"])
        self.feedforward = sends_feedforward(spec)
        selectors = spec.get("selectors", ())
        self.names = {key: sel["name"] for key, sel in zip(self.keys, selectors) if "name" in sel}
        self.ids = {key: sel["id"] for key, sel in zip(self.keys, selectors) if "id" in sel}

    def native_layout(self, by_joint):
        rows = []
        for key in self.keys:
            name, joint, sign, zero = by_joint[key]
            rows.append((self.names.get(key, name), joint, sign, zero))
        layout = self.scalar, tuple(rows), self.fields, self.factors, self.feedforward
        if self.ids:
            return (*layout, tuple(self.ids.get(key) for key in self.keys))
        return layout

    def encode(self, packet, row):
        rows = []
        for key in self.keys:
            values = row(key, self.factors, self.columns, self.feedforward)
            if key in self.names:
                values["name"] = self.names[key]
            if key in self.ids:
                values["id"] = self.ids[key]
            rows.append(values)
        if self.scalar:
            for key in self.columns:
                _put(packet, self.fields[key], rows[0][key])
        else:
            _pack_rows(self.fields, self.columns, packet, rows)


class OutputMap:
    """Resolve selectors and unit factors once for both control and damping."""

    def __init__(self, document):
        io = document["io"]
        self.source = dict(io["joint_state"]["fields"])
        self.packets = {}
        self.transforms = {}
        for role, ep in output_endpoints(io).items():
            parts = [_Part(spec) for spec in ep["bindings"].values()]
            self.packets[role] = dict(ep["fields"]), parts
            transform = _packet_transform(ep)
            if transform is not None:
                self.transforms[role] = transform

    def encode(self, state, stamp, sequence, row):
        result = {}
        for role, (header, parts) in self.packets.items():
            packet = _header(header, self.source, state, stamp, sequence)
            for part in parts:
                part.encode(packet, row)
            if role in self.transforms:
                try:
                    self.transforms[role](packet)
                except (ValueError, TypeError, OverflowError, KeyError) as exc:
                    raise AdapterError(f"io.{role}: cannot encode packet: {exc}") from exc
            result[role] = packet
        return result
