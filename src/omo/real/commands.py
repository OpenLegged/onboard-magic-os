"""Map validated joint targets to ROS fields without creating a node or a writer.

The sender owns authority, freshness and output checks. Verify how the
driver combines gains and effort before enabling any hardware output.
"""

from __future__ import annotations

import re

from .._errors import AdapterError
from ..adapter import CALIBRATION_SCHEMA, Manifest
from ..contract import CONTROL, EFFORT, POSITION_PD, CommandFrame, Effort, _malformed
from .samples import _field, _number, _scale

_PATH = re.compile(r"[a-z][a-z0-9_]*(?:\.[a-z][a-z0-9_]*)*")
_HEADER = ("stamp", "sequence", "frame_id", "meas_stamp")
_EFFORT = ("name", "effort")
_PD = (*_EFFORT, "position", "velocity", "kp", "kd")


def _put(data, path, value):
    *parents, key = path.split(".")
    for part in parents:
        data = data.setdefault(part, {})
    data[key] = value


def _check_paths(paths):
    seen = set()
    for path in paths:
        if not isinstance(path, str) or not _PATH.fullmatch(path):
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


def _header(fields, source, state, stamp, sequence):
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
        # the command clock. A zero stamp remains zero for the freshness gate.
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


def _mapping(spec, mode):
    fields, units = spec["fields"], spec["units"]
    columns = _PD if mode == POSITION_PD else _EFFORT
    if (not isinstance(fields, dict) or not set(columns) <= fields.keys()
            or fields.keys() - {*_HEADER, *_PD, "items"}):
        raise AdapterError(f"io.joint_command.fields: incomplete or unknown fields for {mode}")
    if not isinstance(units, dict) or units.keys() != fields.keys() - {*_HEADER, "name", "items"}:
        raise AdapterError("io.joint_command.units must match the declared numeric fields")
    if "items" in fields:
        _check_paths(fields[k] for k in (*_HEADER, "items") if k in fields)
        _check_paths(fields[k] for k in _PD if k in fields)
    else:
        _check_paths(fields.values())
    if units["effort"] != "Nm":
        raise AdapterError("joint command effort must be in Nm")
    factors = {}
    for key, rad, deg in (
        ("position", "rad", "deg"), ("velocity", "rad/s", "deg/s"),
        ("kp", "Nm/rad", "Nm/deg"), ("kd", "Nm/(rad/s)", "Nm/(deg/s)"),
    ):
        if key in units:
            factors[key] = _scale(units[key], rad, deg)
    return fields, columns, factors


def _row(name, target, correction, factors, effort_mode):
    sign = _number(correction["direction"])
    zero = _number(correction["zero_rad"])
    if sign not in (-1, 1):
        raise AdapterError(f"{name}: direction must be +1 or -1")
    if isinstance(target, Effort):
        return {"name": name, "effort": sign * target.tau}
    if target.kp < 0 or target.kd < 0 or target.tau_min > target.tau_max:
        raise AdapterError(f"{name}: invalid PD gains or torque bounds")
    # q_body = sign * (q_sensor_rad - zero). Angular units scale gains
    # inversely to angles. The direction sign applies to velocity and torque.
    return {
        "name": name,
        "position": _number((sign * target.q_des + zero) / factors["position"]),
        "velocity": _number(sign * target.dq_des / factors["velocity"]),
        "effort": sign * target.tau_ff if effort_mode == "feedforward" else 0.0,
        "kp": _number(target.kp * factors["kp"]),
        "kd": _number(target.kd * factors["kd"]),
    }


def encode_command(
    manifest: Manifest, frame: CommandFrame, *, joint_state: dict, stamp: dict, sequence: int,
) -> dict:
    """Return nested ROS values in the last measured vendor order.

    The caller supplies a separate ROS send time and message sequence. Neither
    changes the controller frame's expiry or sequence. Position PD sends
    either zero or the controller's feedforward term alongside the gains.
    Direct effort commands always carry their own torque. STOP has no generic
    encoding and must be handled by the independently verified stop path.
    """
    problem = _malformed(frame)
    if problem:
        raise AdapterError(problem)
    if frame.kind != CONTROL:
        raise AdapterError("STOP requires a verified driver stop operation")
    try:
        doc, calibration = manifest.document, manifest.calibration
        if calibration is None or calibration["schema"] != CALIBRATION_SCHEMA:
            raise AdapterError("missing or unsupported device calibration")
        if calibration["device_id"] != frame.target_id:
            raise AdapterError("command target does not match calibration device_id")
        if (frame.mode not in (POSITION_PD, EFFORT)
                or frame.mode not in (doc["capabilities"]["command_modes"] or ())):
            raise AdapterError(f"unsupported joint command mode {frame.mode!r}")
        layout = doc["joints"]
        if (layout["state_space"] != "joint" or layout["command_space"] != "joint"
                or layout["transmission_plugin"] != "identity"):
            raise AdapterError("only explicit joint-space identity transmission is supported")
        source = doc["io"]["joint_state"]["fields"]
        fields, columns, factors = _mapping(doc["io"]["joint_command"], frame.mode)
        names = _names(source, joint_state)
        vendor = layout["vendor_map"]
        canonical = set(layout["canonical_order"])
        targets = dict(frame.targets)
        if (len(targets) != len(frame.targets) or set(targets) != canonical
                or set(vendor) != canonical or set(calibration["joints"]) != canonical):
            raise AdapterError("targets, calibration and mapping must cover each canonical joint once")
        by_name = {value: key for key, value in vendor.items()}
        if len(by_name) != len(vendor) or len(names) != len(vendor) or set(names) != set(by_name):
            raise AdapterError("missing, extra or duplicate vendor joints")
        result = _header(fields, source, joint_state, stamp, sequence)
        effort_mode = manifest.effort_mode
        rows = []
        for name in names:
            key = by_name[name]
            rows.append(_row(name, targets[key], calibration["joints"][key], factors, effort_mode))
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
    except (KeyError, TypeError, ValueError, OverflowError, AttributeError) as error:
        raise AdapterError(f"invalid or missing joint command mapping: {error}") from error


def fill_command(message, values: dict, *, set_message_fields=None):
    """Fill a fresh, caller-owned ROS message. Discard it on conversion failure."""
    try:
        if set_message_fields is None:
            from rosidl_runtime_py.set_message import set_message_fields
        set_message_fields(message, values)
    except Exception as error:
        raise AdapterError(f"cannot populate ROS joint command: {error}") from error
    return message
