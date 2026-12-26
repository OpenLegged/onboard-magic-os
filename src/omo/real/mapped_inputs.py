"""Compile named BotLab measurements into a set of physical ROS subscriptions.

Names in io.inputs belong to the project. Several names can read the same
packet, and different packets can supply different columns of the same joint.
Only the validated snapshot crosses the controller boundary.
"""
from __future__ import annotations

import re

from .._errors import AdapterError, ManifestError
from .samples import _field, _number, _scale, _timestamp

_COLUMNS = ("position", "velocity", "effort")
_UNITS = dict(position="rad", velocity="rad/s", effort="Nm")
_STATUS = ("device_ok", "manual_takeover", "stopped")
_METADATA = ("meas_stamp", "frame_id")
_COMMON = {"node", "source", "topic", "type", "qos", "fields"}
_ID = re.compile(r"[a-zA-Z_][a-zA-Z0-9_-]*")
_PATH = re.compile(r"[a-zA-Z_][a-zA-Z0-9_]*(?:\.[a-zA-Z_][a-zA-Z0-9_]*)*")


def _require(ok, key, problem):
    if not ok:
        path = f"io.inputs.{key}" if key else "io.inputs"
        raise ManifestError(f"{path}: {problem}")


def _factor(column, unit):
    if column == "position":
        return _scale(unit, "rad", "deg")
    if column == "velocity":
        return _scale(unit, "rad/s", "deg/s")
    if unit != "Nm":
        raise AdapterError("effort must be in Nm")
    return 1.


def _component(value):
    """A scalar path or one element of a numeric array."""
    if isinstance(value, dict):
        if (value.keys() != {"field", "index"} or type(value["index"]) is not int
                or value["index"] < 0):
            return False
        value = value["field"]
    return isinstance(value, str) and _PATH.fullmatch(value) is not None


def normalize_inputs(doc):
    """Resolve logical bindings once. No ROS imports, discovery, or control."""
    from .graph import _endpoint

    io, layout = doc["io"], doc["joints"]
    specs = io["inputs"]
    _require(isinstance(specs, dict) and specs, "", "expected named inputs")
    names = layout.get("canonical_order")
    _require(isinstance(names, list) and names and all(isinstance(n, str) and n for n in names)
             and len(set(names)) == len(names),
             "", "expected project joint names")
    vendor = layout.setdefault("vendor_map", {n: n for n in names})
    _require(isinstance(vendor, dict) and set(vendor) == set(names)
             and all(isinstance(n, str) and n for n in vendor.values()), "", "invalid vendor_map")
    layout["vendor_map"] = {name: vendor[name] for name in names}
    if io.get("joint_state") is not None:
        _require("joint_state" not in specs and isinstance(io["joint_state"], dict),
                 "", "duplicate or invalid joint_state")
        specs["joint_state"] = {**io.pop("joint_state"), "role": "joint_state"}
    qos = io.setdefault("qos", {})
    _require(isinstance(qos, dict), "", "expected io.qos mapping")
    defaults = qos.get("joint_state")
    coverage, sensors, components, meta = set(), {}, {}, set()
    for alias, spec in list(specs.items()):
        _require(isinstance(alias, str) and _ID.fullmatch(alias) and isinstance(spec, dict),
                 alias, "expected a named ROS binding")
        role = spec.pop("role", None)
        if role == "imu" or (alias == "imu" and role is None and "sensor" not in spec):
            _require(io.get("imu") is None, alias, "duplicate IMU")
            _require(not spec.keys() - (_COMMON | {"units"}), alias, "invalid IMU binding")
            if "qos" in spec:
                qos["imu"] = spec.pop("qos")
            elif alias in qos:
                qos["imu"] = qos[alias]
            clocks = io.get("clocks")
            if isinstance(clocks, dict) and alias in clocks:
                _require(clocks.get("imu", clocks[alias]) == clocks[alias], alias, "conflicting IMU clocks")
                clocks["imu"] = clocks[alias]
            if isinstance(doc["capabilities"].get("sensors"), list):
                doc["capabilities"]["sensors"] = [
                    "imu" if name == alias else name for name in doc["capabilities"]["sensors"]
                ]
            io["imu"] = specs.pop(alias)
            continue
        _require(role in (None, "joint_state"), alias, "invalid input role")
        _require({"topic", "type"} <= spec.keys() and ("node" in spec or "source" in spec),
                 alias, "missing node or source, topic or type")
        if alias in qos:
            spec.setdefault("qos", qos[alias])
        if "qos" not in spec and defaults is not None:
            spec["qos"] = defaults
        try:
            _endpoint(f"inputs.{alias}", spec, spec.get("qos"), [])
        except AdapterError as exc:
            raise ManifestError(str(exc)) from exc
        fields = spec.setdefault("fields", {})
        if isinstance(fields, dict) and "sensor" not in spec and fields.get("stopped") is None:
            fields.pop("stopped", None)
        _require(isinstance(fields, dict) and all(isinstance(p, str) and _PATH.fullmatch(p)
                                                  for p in fields.values()), alias, "invalid field path")
        if "sensor" in spec:
            allowed = _COMMON | {"sensor", "size", "field", "indices"}
            sensor = spec["sensor"]
            _require(isinstance(sensor, str) and sensor.strip(), alias, "invalid sensor")
            field = spec.get("field")
            _require(type(spec.get("size")) is int and spec["size"] > 0, alias, "expected positive sensor size")
            size = spec["size"]
            if sensor in sensors:
                _require(sensors[sensor] == size, alias, "inconsistent sensor size")
                _require(sensor in components and "indices" in spec, alias, "duplicate sensor")
            sensors[sensor] = size
            if "indices" in spec:
                indices = spec["indices"]
                _require(isinstance(indices, list) and indices
                         and all(type(i) is int and 0 <= i < size for i in indices),
                         alias, "invalid sensor indices")
                seen = components.setdefault(sensor, set())
                _require(len(set(indices)) == len(indices) and seen.isdisjoint(indices),
                         alias, "duplicate sensor component")
                seen.update(indices)
                size = len(indices)
            if isinstance(field, list):
                _require(len(field) == size and all(map(_component, field)),
                         alias, "expected one scalar path or indexed field per sensor component")
            else:
                _require(isinstance(field, str) and _component(field), alias, "expected a sensor field")
            _require(not fields.keys() - {"stamp", "publish_stamp"}, alias, "invalid sensor fields")
        else:
            allowed = _COMMON | {"joint", "joints", "units", "index", "selectors", "unused"}
            if alias in names and "joints" not in spec and "joint" not in spec and role is None:
                spec["joint"] = alias
            single = "joint" in spec
            if single:
                _require("joints" not in spec and "items" not in fields, alias, "ambiguous joint binding")
                selected = [spec["joint"]]
            else:
                selected = spec.setdefault("joints", list(names))
            _require(isinstance(selected, list) and selected and all(n in names for n in selected)
                     and len(set(selected)) == len(selected), alias, "invalid or duplicate project joints")
            if "index" in spec:
                _require(single and type(spec["index"]) is int and spec["index"] >= 0,
                         alias, "index requires one joint and a nonnegative index")
            if "unused" in spec:
                unused = spec["unused"]
                _require(not single and "selectors" in spec and isinstance(unused, list) and unused
                         and all(type(i) is int and i >= 0 for i in unused)
                         and unused == sorted(set(unused)), alias, "invalid unused input slots")
            if not single and spec.get("type") == "sensor_msgs/msg/JointState" and not fields:
                fields.update(name="name", stamp="header.stamp", **{k: k for k in _COLUMNS})
                spec.setdefault("units", dict(_UNITS))
            columns = set(_COLUMNS).intersection(fields)
            _require(columns and not fields.keys() - {*_COLUMNS, *_STATUS, *_METADATA,
                                                      "stamp", "publish_stamp", "items", "name", "id"},
                     alias, "expected joint measurement fields")
            units = spec.get("units")
            _require(isinstance(units, dict) and units.keys() == columns, alias, "units must match fields")
            for col in columns:
                try:
                    _factor(col, units[col])
                except AdapterError as exc:
                    raise ManifestError(f"io.inputs.{alias}: {exc}") from exc
                for name in selected:
                    _require((name, col) not in coverage, alias, f"duplicate {name}.{col}")
                    coverage.add((name, col))
            meta.update(fields.keys() & {*_STATUS, *_METADATA})
        _require(not spec.keys() - allowed, alias, f"unknown keys {list(spec.keys() - allowed)}")
        if io.get("clocks") is not None:
            clocks = io["clocks"]
            _require(isinstance(clocks, dict) and clocks.get(alias, clocks.get("joint_state")) == "ros"
                     and "stamp" in fields, alias, "requires ROS clock and stamp field")
    for sensor, seen in components.items():
        _require(len(seen) == sensors[sensor], sensor, "missing sensor components")
    if not qos:
        qos["joint_state"] = next(iter(specs.values())).get("qos") if specs else None
    missing = [f"{n}.{k}" for n in names for k in _COLUMNS if (n, k) not in coverage]
    _require(not missing, "", f"missing project measurements {', '.join(missing)}")
    # Only our internal sample contract is fixed. It has no ROS topic.
    io["joint_state"] = {"fields": {key: key for key in ("stamp", "name", *_COLUMNS, *sorted(meta))},
                         "units": dict(_UNITS)}
    if io.get("clocks") is not None:
        io["clocks"]["joint_state"] = "ros"
    declared = doc["capabilities"].get("sensors")
    if declared is None or (isinstance(declared, list) and "joint_state" not in declared):
        _require(all(isinstance(k, str) and (k in specs or k in sensors or k == "imu")
                     for k in (declared or ())), "", "unknown sensor capability")
        doc["capabilities"]["sensors"] = ["joint_state"] + (["imu"] if io.get("imu") else [])
    # Status fields on a shared packet must not give the same bit two
    # different meanings after the packet has been reduced to one sample.
    for role, ep in input_endpoints(io).items():
        statuses = {}
        for spec in ep["bindings"].values():
            for key in _STATUS:
                path = spec["fields"].get(key)
                if path:
                    _require(statuses.setdefault(path, key) == key, role,
                             f"conflicting status field {path}")


def _input_identity(spec):
    """Keep a named ROS node distinct from an explicitly declared DDS source."""
    return {key: spec[key] for key in ("node", "source") if key in spec}


def _same_input_endpoint(ep, spec, qos):
    identity = _input_identity(ep)
    return (len(identity) == 1 and all(identity.values()) and identity == _input_identity(spec)
            and ep["topic"] == spec["topic"] and ep["type"] == spec["type"] and ep["qos"] == qos)


def input_endpoints(io, joints_only=False):
    """Group by physical topic, retaining logical identities in the recording."""
    endpoints = {}
    by_topic = {}
    for alias, spec in io["inputs"].items():
        topic = spec["topic"]
        role = by_topic.setdefault(topic, f"inputs.{alias}")
        if joints_only and "sensor" in spec:
            continue
        qos = spec.get("qos")
        ep = endpoints.setdefault(role, {**_input_identity(spec), "type": spec["type"], "topic": topic,
                                         "qos": qos, "bindings": {}})
        _require(_same_input_endpoint(ep, spec, qos), alias, "conflicting shared topic")
        ep["bindings"][alias] = spec
    imu = io.get("imu")
    topic = imu.get("topic") if isinstance(imu, dict) else None
    if not joints_only and isinstance(topic, str) and topic in by_topic:
        ep = endpoints[by_topic[topic]]
        _require(all(ep.get(k) == imu.get(k) for k in ("node", "source", "type"))
                 and ep["qos"] == io["qos"].get("imu"), "imu", "conflicting shared topic")
        ep["shared_imu"] = imu
    return endpoints


def _select(value, index, alias):
    if index is None:
        return value
    if not isinstance(value, list) or index >= len(value):
        raise AdapterError(f"{alias}: joint index out of range")
    return value[index]


def _vector(message, spec, alias):
    field = spec["field"]
    if isinstance(field, list):
        return tuple(_number(_field(message, path) if isinstance(path, str) else
                             _select(_field(message, path["field"]), path["index"], alias)) for path in field)
    value = _field(message, field)
    values = value if isinstance(value, list) else [value]
    if len(values) != (len(spec["indices"]) if "indices" in spec else spec["size"]):
        raise AdapterError(f"{alias}: sensor size mismatch")
    return tuple(_number(v) for v in values)


def _selected_slots(spec, message, rows, size, alias):
    """Resolve identities against this packet. Never compact or cache physical indices."""
    selectors, fields = spec["selectors"], spec["fields"]
    unused = spec.get("unused", ())
    if unused:
        if unused[-1] >= size:
            raise AdapterError(f"{alias}: unused input slot out of range")
        unused = set(unused)
    by_key = {}
    for key in ("name", "id"):
        wanted = {s[key] for s in selectors if key in s}
        if not wanted:
            continue
        values = rows if rows is not None else _field(message, fields[key])
        if not isinstance(values, list) or len(values) != size:
            raise AdapterError(f"{alias}: {key} length mismatch")
        for i, value in enumerate(values):
            if i in unused:
                continue
            if rows is not None:
                value = _field(value, fields[key])
            if key == "id":
                if type(value) is not int or not 0 <= value < 2**63:
                    raise AdapterError(f"{alias}: expected non-negative integer joint ID")
            elif not isinstance(value, str):
                raise AdapterError(f"{alias}: expected joint name string")
            if value in wanted:
                if (key, value) in by_key:
                    raise AdapterError(f"{alias}: duplicate joint {key} {value!r}")
                by_key[key, value] = i

    slots = []
    for selector in selectors:
        key, value = next(iter(selector.items()))
        slot = value if key == "index" else by_key.get((key, value))
        if slot is None or not 0 <= slot < size or slot in unused:
            raise AdapterError(f"{alias}: missing joint or out-of-range {key} {value!r}")
        slots.append(slot)
    if len(set(slots)) != len(slots):
        raise AdapterError(f"{alias}: multiple joints select the same input slot")
    return slots


class InputMap:
    """One subscription per topic. Joint identity never depends on arrival order."""

    def __init__(self, endpoints, vendor):
        self.sources = {}
        self.imu_source = None
        self.names = list(vendor.values())
        for ep in endpoints:
            if "bindings" not in ep or ep["direction"] != "read":
                continue
            if "shared_imu" in ep:
                self.imu_source = ep["role"]
            readers = self.sources[ep["role"]] = []
            for alias, spec in ep["bindings"].items():
                fields = spec["fields"]
                if "sensor" in spec:
                    readers.append((alias, spec, (), {}))
                    continue
                selected = [spec["joint"]] if "joint" in spec else spec["joints"]
                order = tuple(vendor[n] for n in selected)
                factors = {k: _factor(k, spec["units"][k]) for k in _COLUMNS if k in fields}
                readers.append((alias, spec, order, factors))

    def assemble(self, messages, received, *, receipt, previous=None, aligned=None):
        columns = {key: {} for key in _COLUMNS}
        status, sensors, stamps = {}, {}, []
        progress, measured, parts = {}, {}, {}
        for role, readers in self.sources.items():
            message, arrival = messages[role], received[role]
            for alias, spec, order, factors in readers:
                fields = spec["fields"]
                stamp = _timestamp(message, fields) if not receipt and "stamp" in fields else None
                if not receipt and (stamp is None or not 0 < stamp <= arrival):
                    raise AdapterError(f"{alias}: unset or future measurement")
                marker = (_timestamp(message, {"stamp": fields["publish_stamp"]})
                          if receipt and "publish_stamp" in fields else stamp)
                if marker is not None:
                    if marker <= 0 or (previous and marker < previous.get(alias, 0)):
                        raise AdapterError(f"{alias}: unset or out-of-order sensor stamp")
                    progress[alias] = marker
                stamps.append(arrival if receipt else stamp)
                if "sensor" in spec:
                    name = spec["sensor"]
                    values = _vector(message, spec, alias)
                    if "indices" in spec:
                        if name not in parts:
                            parts[name] = [None] * spec["size"]
                        for i, dest in enumerate(spec["indices"]):
                            parts[name][dest] = values[i]
                    else:
                        sensors[name] = values
                    continue
                self._joint(columns, message, spec, alias, order, factors)
                for key in (*_STATUS, *_METADATA):
                    if key not in fields:
                        continue
                    value = _field(message, fields[key])
                    if key == "meas_stamp":
                        from .commands import _time

                        value = _time(value, key)
                        if measured.setdefault(role, value) != value:
                            raise AdapterError(f"{alias}: inconsistent {key}")
                        continue
                    if key in _STATUS:
                        if type(value) is not bool:
                            raise AdapterError(f"{alias}.{key}: expected boolean")
                        if key == "manual_takeover":
                            value = value or status.get(key, False)
                        else:
                            value = value and status.get(key, True)
                    elif key in status and status[key] != value:
                        raise AdapterError(f"{alias}: inconsistent {key}")
                    status[key] = value
        for name, values in parts.items():
            sensors[name] = tuple(values)
        if measured:
            value = next(iter(measured.values()))
            if any(other != value for other in measured.values()):
                # Only a live sender with a previous complete sample can
                # wait for a late peer. Offline recordings must be coherent.
                if not aligned or all(received[k] != aligned.get(k) for k in measured):
                    raise AdapterError("inconsistent meas_stamp")
                value = None
            status["meas_stamp"] = value
        oldest = min(stamps)
        joint = {key: [values[n] for n in self.names] for key, values in columns.items()}
        joint.update(name=self.names.copy(), stamp=oldest, latest_stamp=max(stamps), **status)
        return joint, sensors, progress

    @staticmethod
    def _joint(columns, message, spec, alias, order, factors):
        fields = spec["fields"]
        rows = None
        if "items" in fields:
            rows = _field(message, fields["items"])
            if not isinstance(rows, list) or ("selectors" not in spec and len(rows) != len(order)):
                raise AdapterError(f"{alias}: joint item count mismatch")

            def read(key):
                return [_field(row, fields[key]) for row in rows]
        else:
            def read(key):
                value = _select(_field(message, fields[key]), spec.get("index"), alias)
                return [value] if "joint" in spec else value
        if "selectors" in spec:
            if "items" in fields:
                size = len(rows)
            else:
                data = {key: read(key) for key in factors}
                size = None
                for values in data.values():
                    if not isinstance(values, list) or (size is not None and len(values) != size):
                        raise AdapterError(f"{alias}: inconsistent joint column size")
                    size = len(values)
            slots = _selected_slots(spec, message, rows, size, alias)
            for key, factor in factors.items():
                for i, slot in enumerate(slots):
                    value = _field(rows[slot], fields[key]) if "items" in fields else data[key][slot]
                    columns[key][order[i]] = _number(value) * factor
            return
        names = read("name") if "name" in fields else order
        if (not isinstance(names, (tuple, list)) or len(names) != len(order)
                or not all(isinstance(n, str) for n in names) or set(names) != set(order)):
            raise AdapterError(f"{alias}: unexpected or duplicate vendor joints")
        for key, factor in factors.items():
            values = read(key)
            if not isinstance(values, list) or len(values) != len(order):
                raise AdapterError(f"{alias}: {key} length mismatch")
            for i, name in enumerate(names):
                columns[key][name] = _number(values[i]) * factor

    def snapshot(self, messages, received, *, receipt, previous=None, aligned=None):
        """Keep the original packets so an offline replay can verify every source."""
        for role in self.sources:
            if role not in messages or role not in received:
                raise AdapterError(f"{role}: missing mapped input")
        sources = {k: messages[k] for k in self.sources}
        times = {k: received[k] for k in self.sources}
        joint, measurements, markers = self.assemble(
            sources, times, receipt=receipt, previous=previous, aligned=aligned,
        )
        result = {
            "sources": sources, "source_received_s": times,
            "joint_state": joint, "received_s": max(received.values()),
            "received_by_role_s": {"joint_state": min(times.values())},
        }
        imu_source = self.imu_source or "imu"
        if imu_source in messages:
            result["imu"] = messages[imu_source]
            result["received_by_role_s"]["imu"] = received[imu_source]
        return result, measurements, markers
