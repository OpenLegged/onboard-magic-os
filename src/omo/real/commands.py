"""Map validated joint targets to ROS fields without creating a node or a writer.

The sender owns authority, freshness and output checks. Verify how the
driver combines gains and effort before enabling any hardware output.
"""

from __future__ import annotations

import re

from .._errors import AdapterError
from .._kernel import native
from ..adapter import CALIBRATION_SCHEMA, Manifest
from ..adapter.manifest import COMMAND_FIELDS
from ..contract import CONTROL, EFFORT, POSITION_PD, TARGET_TYPES, CommandFrame, Effort, _malformed
from .samples import _field, _number, _scale

_PATH = re.compile(r"[a-z][a-z0-9_]*(?:\.[a-z][a-z0-9_]*)*")
_OUTPUT_PATH = re.compile(_PATH.pattern, re.ASCII | re.IGNORECASE)
_HEADER = ("stamp", "sequence", "frame_id", "meas_stamp")
_SI = dict(effort="Nm", position="rad", velocity="rad/s", kp="Nm/rad", kd="Nm/(rad/s)")
_TARGET_FIELDS = {
    POSITION_PD: ("q_des", "dq_des", "kp", "kd", "tau_ff", "tau_min", "tau_max"),
    EFFORT: ("tau",),
}


def _put(data, path, value):
    *parents, key = path.split(".")
    for part in parents:
        data = data.setdefault(part, {})
    data[key] = value


def _check_paths(paths, *, mapped=False):
    pattern = _OUTPUT_PATH if mapped else _PATH
    seen = set()
    for path in paths:
        if not isinstance(path, str) or not pattern.fullmatch(path):
            raise AdapterError(f"invalid ROS field path {path!r}")
        if any(path == key or path.startswith(key + ".") or key.startswith(path + ".")
               for key in seen):
            raise AdapterError(f"conflicting ROS field path {path!r}")
        seen.add(path)


def _time(value, name):
    if (not isinstance(value, dict) or set(value) != {"sec", "nanosec"}
            or type(value["sec"]) is not int or not 0 <= value["sec"] < 2**31
            or type(value["nanosec"]) is not int or not 0 <= value["nanosec"] < 10**9):
        raise AdapterError(f"invalid ROS {name}")
    return {"sec": value["sec"], "nanosec": value["nanosec"]}


def _header(fields, source, state, stamp, sequence, *, result=None):
    if result is None:
        result = {}
    if "stamp" in fields:
        _put(result, fields["stamp"], _time(stamp, "stamp"))
    if "sequence" in fields:
        if type(sequence) is not int or not 0 <= sequence < 2**32:
            raise AdapterError("sequence must be an unsigned 32-bit integer")
        _put(result, fields["sequence"], sequence)
    for key in ("frame_id", "meas_stamp"):
        if key not in fields:
            continue
        # Echo the measured metadata, never generate a measurement time from
        # the command clock. Even in receipt-time mode a zero remains zero.
        value = _field(state, source.get(key, fields[key]))
        if key == "meas_stamp":
            value = _time(value, key)
        elif not isinstance(value, str):
            raise AdapterError("frame_id must be a string")
        _put(result, fields[key], value)
    return result


def _names(source, state):
    if "items" in source:
        items = _field(state, source["items"])
        if not isinstance(items, list):
            raise AdapterError("expected a joint state item array")
        names = [_field(item, source["name"]) for item in items]
    else:
        names = _field(state, source["name"])
    if not isinstance(names, list) or not all(isinstance(n, str) and n.strip() for n in names):
        raise AdapterError("expected a joint state name array")
    return names


def _command_mapping(document):
    io = document["io"]
    return _mapping(io["joint_command"], mapped="outputs" in io)


def _mapping(spec, *, mapped=False):
    fields = spec["fields"]
    prefix = "" if mapped else "io.joint_command."
    if (not isinstance(fields, dict) or not fields.keys() & set(COMMAND_FIELDS)
            or fields.keys() - {*_HEADER, *COMMAND_FIELDS, "name", "items"}):
        raise AdapterError(f"{prefix}fields: incomplete or unknown command fields")
    columns = tuple(k for k in ("name", *COMMAND_FIELDS) if k in fields)
    defaults = {k: v for k, v in _SI.items() if k in fields}
    units = spec.get("units", defaults)
    if not isinstance(units, dict) or units.keys() != defaults.keys():
        raise AdapterError(f"{prefix}units must match the declared numeric fields")
    if "items" in fields:
        _check_paths((fields[k] for k in (*_HEADER, "items") if k in fields), mapped=mapped)
        _check_paths((fields[k] for k in ("name", *COMMAND_FIELDS) if k in fields), mapped=mapped)
    else:
        _check_paths(fields.values(), mapped=mapped)
    if "effort" in units and units["effort"] != "Nm":
        raise AdapterError("joint command effort must be in Nm")
    factors = {}
    for key, rad, deg in (
        ("position", "rad", "deg"), ("velocity", "rad/s", "deg/s"),
        ("kp", "Nm/rad", "Nm/deg"), ("kd", "Nm/(rad/s)", "Nm/(deg/s)"),
    ):
        if key in units:
            factors[key] = _scale(units[key], rad, deg)
    return fields, columns, factors


def _row(name, target, sign, zero, factors, effort_mode, columns):
    row = {"name": name} if "name" in columns else {}
    if isinstance(target, Effort):
        row["effort"] = sign * target.tau
        return row
    if target.kp < 0 or target.kd < 0 or target.tau_min > target.tau_max:
        raise AdapterError(f"{name}: invalid PD gains or torque bounds")
    # q_body = sign * (q_sensor_rad - zero). Angular units scale gains
    # inversely to angles. The direction sign applies to velocity and torque.
    if "position" in columns:
        row["position"] = _number((sign * target.q_des + zero) / factors["position"])
    if "velocity" in columns:
        row["velocity"] = _number(sign * target.dq_des / factors["velocity"])
    if "effort" in columns:
        row["effort"] = sign * target.tau_ff if effort_mode == "feedforward" else 0.0
    if "kp" in columns:
        row["kp"] = _number(target.kp * factors["kp"])
    if "kd" in columns:
        row["kd"] = _number(target.kd * factors["kd"])
    return row


def _pack_rows(fields, columns, result, rows):
    if "items" in fields:
        items = []
        for row in rows:
            item = {}
            for key in columns:
                _put(item, fields[key], row[key])
            items.append(item)
        _put(result, fields["items"], items)
    else:
        for key in columns:
            _put(result, fields[key], [row[key] for row in rows])
    return result


class CommandEncoder:
    """One sender's layout. Only the latest measured order is retained."""

    def __init__(self, manifest: Manifest):
        self._manifest = manifest
        self._binding = None

    def prepare(self, target_id, mode):
        """Resolve fixed project fields once, before the first timed write."""
        manifest = self._manifest
        doc, calibration = manifest.document, manifest.calibration
        raw = manifest.permits_sensor_coordinates(target_id) and mode == POSITION_PD
        if not raw and (calibration is None or calibration["schema"] != CALIBRATION_SCHEMA):
            raise AdapterError("missing or unsupported device calibration")
        if not raw and calibration["device_id"] != target_id:
            raise AdapterError("command target does not match calibration device_id")
        if mode not in (POSITION_PD, EFFORT) or mode not in manifest.controller_modes:
            raise AdapterError(f"unsupported joint command mode {mode!r}")
        layout = doc["joints"]
        if (layout["state_space"] != "joint" or layout["command_space"] != "joint"
                or layout["transmission_plugin"] != "identity"):
            raise AdapterError("only explicit joint-space identity transmission is supported")
        fields, columns, factors = _command_mapping(doc)
        self._attrs = _TARGET_FIELDS[mode]
        canonical = set(layout["canonical_order"])
        vendor = layout["vendor_map"]
        if set(vendor) != canonical or (not raw and set(calibration["joints"]) != canonical):
            raise AdapterError("targets, calibration and mapping must cover each canonical joint once")
        by_name = {}
        for key, name in vendor.items():
            correction = None if raw else calibration["joints"][key]
            sign = _number(correction["direction"]) if correction is not None else 1
            zero = _number(correction["zero_rad"]) if correction is not None else 0
            if sign not in (-1, 1):
                raise AdapterError(f"{name}: direction must be +1 or -1")
            by_name[name] = (name, key, sign, zero)
        if len(by_name) != len(vendor):
            raise AdapterError("missing, extra or duplicate vendor joints")

        # Flat rows can be written with their final ROS keys in one pass.
        # Parallel arrays and nested row fields use the generic packer.
        self._binding = None
        self._flat = "items" in fields and all("." not in fields[k] for k in columns)
        self._fields, self._columns, self._factors = dict(fields), columns, factors
        self._source = dict(doc["io"]["joint_state"]["fields"])
        self._effort_mode = manifest.effort_mode
        self._canonical, self._by_name = canonical, by_name
        self._names, self._ordered = None, ()
        self._plan = None
        self._outputs = None
        if "outputs" in doc["io"]:
            from .mapped_outputs import OutputMap

            self._outputs = OutputMap(doc)
            self._by_joint = {row[1]: row for row in by_name.values()}
            self._binding = (target_id, mode)
            return
        paths = ("name", "items") if "items" in self._source else ("name",)
        if (getattr(native, "joint_command", None) is not None
                and all(type(name) is str and name.strip() for name in by_name)
                and all(type(self._source.get(k)) is str and self._source[k] for k in paths)):
            # Split dotted paths once. The native loop reads the current vendor
            # order, then writes final item dictionaries or parallel arrays.
            self._plan = (
                tuple(self._source["items"].split(".")) if "items" in self._source else None,
                tuple(self._source["name"].split(".")),
                tuple(fields["items"].split(".")) if "items" in fields else None,
                tuple(tuple(fields[k].split(".")) for k in columns),
                tuple(factors[k] for k in columns if k not in ("name", "effort")),
                self._effort_mode == "feedforward", TARGET_TYPES[mode], self._attrs, columns,
            )
        self._binding = (target_id, mode)

    def __call__(self, frame: CommandFrame, *, joint_state: dict, stamp: dict, sequence: int) -> dict:
        problem = _malformed(frame)
        if problem:
            raise AdapterError(problem)
        return self.encode_checked(frame, joint_state=joint_state, stamp=stamp, sequence=sequence)

    def native_outputs(self, target_id, mode, state, endpoints):
        """Freeze the verified selectors, gains and unit conversions before the first decision."""
        if self._binding != (target_id, mode):
            self.prepare(target_id, mode)
        packets = []
        if endpoints.keys() != self._outputs.packets.keys():
            raise AdapterError("mapped output endpoints changed before streaming")
        for role in endpoints:
            header, parts = self._outputs.packets[role]
            # Validate all echoed metadata, including its type, before arming
            # the writer. Timestamps are refreshed by C++ for every publish.
            _header(header, self._source, state, {"sec": 0, "nanosec": 0}, 0)
            frame_id = None
            if "frame_id" in header:
                frame_id = _field(state, self._source.get("frame_id", header["frame_id"]))
            layouts = tuple((scalar, tuple(self._by_joint[name] for name in keys), fields, factors,
                             effort_mode == "feedforward")
                            for scalar, keys, fields, _, factors, effort_mode in parts)
            packets.append((header.get("frame_id"), frame_id, layouts))
        return tuple(packets), TARGET_TYPES[mode], self._attrs

    def prepare_checked(self, frame: CommandFrame, *, joint_state, stamp, prepare):
        """Stage a supervised command directly in the native publisher's buffer."""
        if self._binding != (frame.target_id, frame.mode):
            self.prepare(frame.target_id, frame.mode)
        if self._plan is not None and self._flat and len(self._plan[2]) == 1:
            header = _header(self._fields, self._source, joint_state, stamp, frame.sequence)
            token = prepare(header, (self._plan, self._by_name, dict(frame.targets), joint_state))
            if token is not NotImplemented:
                return token
        # Keep the dictionary path for other layouts and exact diagnostics.
        return prepare(self.encode_checked(frame, joint_state=joint_state, stamp=stamp, sequence=frame.sequence))

    def encode_checked(self, frame: CommandFrame, *, joint_state: dict, stamp: dict, sequence: int) -> dict:
        """Encode an immutable target already accepted by the session supervisor."""
        if frame.kind != CONTROL:
            raise AdapterError("STOP requires a verified driver stop operation")
        try:
            if self._binding != (frame.target_id, frame.mode):
                self.prepare(frame.target_id, frame.mode)
            targets = dict(frame.targets)
            complete = len(targets) == len(frame.targets) and targets.keys() == self._canonical
            if self._plan is not None and complete:
                result = native.joint_command(self._plan, self._by_name, targets, joint_state)
                if result is not NotImplemented:
                    return _header(self._fields, self._source, joint_state, stamp, sequence, result=result)
            # Portable path also supplies the exact diagnostic for rejected input.
            names = tuple(_names(self._source, joint_state))
            if names != self._names:
                if len(names) != len(self._by_name) or set(names) != self._by_name.keys():
                    raise AdapterError("missing, extra or duplicate vendor joints")
                self._ordered = tuple(self._by_name[name] for name in names)
                self._names = names
            if not complete:
                raise AdapterError("targets, calibration and mapping must cover each canonical joint once")
            if self._outputs is not None:
                def row(key, factors, columns, effort_mode):
                    name, _, sign, zero = self._by_joint[key]
                    return _row(name, targets[key], sign, zero, factors, effort_mode, columns)

                return self._outputs.encode(joint_state, stamp, sequence, row)
            result = _header(self._fields, self._source, joint_state, stamp, sequence)
            rows = [_row(name, targets[key], sign, zero, self._factors, self._effort_mode, self._columns)
                    for name, key, sign, zero in self._ordered]
            return _pack_rows(self._fields, self._columns, result, rows)
        except (KeyError, TypeError, ValueError, OverflowError, AttributeError) as error:
            raise AdapterError(f"invalid or missing joint command mapping: {error}") from error


def encode_command(
    manifest: Manifest, frame: CommandFrame, *, joint_state: dict, stamp: dict, sequence: int,
) -> dict:
    """One-shot equivalent of the live encoder for offline inspection and replay."""
    return CommandEncoder(manifest)(frame, joint_state=joint_state, stamp=stamp, sequence=sequence)


def fill_command(message, values: dict, *, set_message_fields=None):
    """Fill a fresh, caller-owned ROS message. Discard it on conversion failure."""
    try:
        if set_message_fields is None:
            from rosidl_runtime_py.set_message import set_message_fields
        set_message_fields(message, values)
    except Exception as error:
        raise AdapterError(f"cannot populate ROS joint command: {error}") from error
    return message
