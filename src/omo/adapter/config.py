"""Public Sim2Real YAML. Compile only declared fields into the device runtime's layout."""
from __future__ import annotations

import difflib
import hashlib
import json
import re
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

from botlab.compat import zip
from botlab.sdk._limits import resolve_limits

from .._errors import AdapterError, ManifestError
from ..torque_speed import load_simulation_limits
from .manifest import (
    ADAPTER_INTERFACE_VERSION,
    CALIBRATION_SCHEMA,
    COMMAND_FIELDS,
    ProjectControl,
    _bind_damping,
    _finite,
    _positive,
    _require,
    _text,
    _validate_profile,
)
from .project import resources
from .routes import compile_routes, expand_groups

_TOP = {"io", "lifecycle", "calibration", "inference", "sender_watchdog", "selfcheck", "teleop"}
_IO = {"inputs", "outputs", "command_hz", "vendor_map", "services", "clocks"}
_MEASUREMENTS = {"position": "rad", "velocity": "rad/s", "effort": "Nm"}
_IMU = {"orientation", "angular_velocity", "linear_acceleration"}
_IMU_UNITS = {"angular_velocity": "rad/s", "linear_acceleration": "m/s^2"}
_ADDRESS = {"node", "topic", "type"}
_BINDING = _ADDRESS | {"fields", "qos"}
_CLOCKS = {"stamp", "publish_stamp"}
_REPLACEMENTS = {
    "adapter": "the automatically generated recording identity",
    "calibration.schema": "the built-in calibration format",
    "calibration.version": "the automatically generated calibration digest",
    "limits": "*.preset.yaml → limits",
    "joints": "io.vendor_map and preset jointNames",
    "robot": "Robot(..., preset=...) in controller.py",
    "capabilities": "io.inputs",
    "behaviors": "preset kp/kd and lifecycle",
    "protection": "sender_watchdog",
    "conditioning": "preset limits and config/runtime.yaml",
    "io.rates": "io.command_hz",
    "io.joint_command": "io.outputs",
    "io.joint_state": "io.inputs",
    "io.imu": "io.inputs.imu",
    "io.qos": "qos on each input or output",
    "io.freshness": "the age and skew metrics in the monitor",
    "freshness": "the age and skew metrics in the monitor",
    "qos": "qos on each input or output",
    "vendor_map": "io.vendor_map",
    "services": "io.services",
    "clocks": "io.clocks",
}


def _keys(obj, path, allowed, errors):
    if not isinstance(obj, dict):
        errors.append(f"{path or 'sim2real'}: expected a mapping")
        return {}
    prefix = f"{path}." if path else ""
    for name in obj:
        if not isinstance(name, str):
            errors.append(f"{path}: expected string keys")
            continue
        if name in allowed:
            continue
        full = prefix + name
        hint = _REPLACEMENTS.get(full)
        if name == "effort_mode" and path.startswith("io.outputs."):
            hint = "fields.joints.effort: effort or fields.joints.effort: {constant: 0}"
        near = difflib.get_close_matches(name, sorted(allowed), n=1, cutoff=.67)
        message = f"unknown field {full!r}"
        if hint:
            message += f". Use {hint}"
        elif near:
            message += f". Did you mean {prefix + near[0]!r}?"
        errors.append(message)
    return obj


def _bindings(io, group, errors):
    specs = io[group]
    if not isinstance(specs, dict) or not specs:
        errors.append(f"io.{group}: expected named bindings")
        return
    for alias, spec in specs.items():
        path = f"io.{group}.{alias}"
        if not isinstance(spec, dict) or not isinstance(alias, str) or not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_-]*", alias):
            errors.append(f"{path}: invalid binding")
            continue
        if group == "services":
            _keys(spec, path, {"node", "type", "service"}, errors)
            continue
        if group == "outputs":
            keys = _BINDING | {"joint", "joints", "units", "constants", "encoder", "source"}
            fields = {*COMMAND_FIELDS, "stamp", "name", "id", "items", "sequence", "frame_id", "meas_stamp"}
            units = set(COMMAND_FIELDS)
        elif "sensor" in spec:
            keys = _BINDING | {"sensor", "field", "indices", "size"}
            fields, units = _CLOCKS, set()
            if isinstance(spec.get("field"), list):
                for i, component in enumerate(spec["field"]):
                    if isinstance(component, dict):
                        _keys(component, f"{path}.field[{i}]", {"field", "index"}, errors)
        elif _is_imu(alias, spec):
            keys = _BINDING | {"role", "units"}
            fields, units = _CLOCKS | _IMU, set(_IMU_UNITS)
        else:
            keys = _BINDING | {"joint", "joints", "index", "role", "units"}
            fields = _CLOCKS | set(_MEASUREMENTS) | {
                "items", "name", "id", "meas_stamp", "frame_id", "device_ok", "manual_takeover",
            }
            units = set(_MEASUREMENTS)
        if group == "inputs":
            keys = keys | {"source"}
        _keys(spec, path, keys, errors)
        for key, valid in (("qos", {"reliability", "depth", "durability"}), ("fields", fields), ("units", units)):
            if key in spec:
                _keys(spec[key], f"{path}.{key}", valid, errors)


def _is_imu(alias, spec):
    return spec.get("role") == "imu" or (
        "sensor" not in spec and "role" not in spec
        and (alias == "imu" or spec.get("type") == "sensor_msgs/msg/Imu")
    )


def check_keys(document):
    """Collect independent typos before doing any project I/O or handoff."""
    errors = []
    doc = _keys(document, "", _TOP, errors)
    for name, keys in (
        ("inference", {"ort_threads", "cpu_affinity"}),
        ("teleop", {"keyboard"}),
        ("sender_watchdog", {"health_s", "ttl_s", "target_timeout_s"}),
        ("calibration", {"device_id", "joints", "imu", "sine_max_velocity"}),
        ("lifecycle", {"on_start", "on_stop", "command_timeout_s"}),
        ("io", _IO),
    ):
        if name in doc:
            _keys(doc[name], name, keys, errors)
    if isinstance(doc.get("teleop"), dict) and "keyboard" in doc["teleop"]:
        _keys(doc["teleop"]["keyboard"], "teleop.keyboard", {"axes", "actions"}, errors)
    if isinstance(doc.get("lifecycle"), dict):
        for section in ("on_start", "on_stop"):
            steps = doc["lifecycle"].get(section)
            for i, step in enumerate(steps if isinstance(steps, list) else []):
                keys = {"action", "kd", "duration_s"} if isinstance(step, dict) and "action" in step else {"command"}
                _keys(step, f"lifecycle.{section}[{i}]", keys, errors)
    if isinstance(doc.get("io"), dict):
        for group in ("inputs", "outputs", "services"):
            if group in doc["io"]:
                _bindings(doc["io"], group, errors)
    cal = doc.get("calibration")
    if isinstance(cal, dict):
        if "imu" in cal:
            _keys(cal["imu"], "calibration.imu", {"sensor_to_body_wxyz", "gyro_bias_rad_s", "accel_bias_m_s2"}, errors)
        if isinstance(cal.get("joints"), dict):
            for key, row in cal["joints"].items():
                _keys(row, f"calibration.joints.{key}", {"direction", "zero_rad"}, errors)
    if errors:
        raise ManifestError("\n".join(errors))
    _require(doc.get("selfcheck", []) == [], "selfcheck", "custom checks are not implemented, omit or use []")
    if "sender_watchdog" in doc:
        _require(doc["sender_watchdog"], "sender_watchdog", "omit when no timeout is enabled")
        for key, value in doc["sender_watchdog"].items():
            _positive(value, f"sender_watchdog.{key}")
    if "calibration" in doc:
        _require(_text(cal.get("device_id")), "calibration.device_id", "expected the device being calibrated")


def _endpoints(io):
    from ..real.graph import _endpoint

    inputs = io.get("inputs")
    _require(inputs, "io.inputs", "expected joint feedback")
    clocks = io.get("clocks")
    if "clocks" in io:
        aliases = set(inputs) | {"joint_state"}
        if any(_is_imu(key, spec) for key, spec in inputs.items()):
            aliases.add("imu")
        _require(isinstance(clocks, dict) and clocks and all(
            alias in aliases and clock == "ros" for alias, clock in clocks.items()
        ), "io.clocks", "expected ros for known input aliases")
    for group in ("inputs", "outputs", "services"):
        for alias, spec in io.get(group, {}).items():
            path = f"io.{group}.{alias}"
            service = group == "services"
            required = {"node", "type", "service"} if service else _ADDRESS
            if not service and "source" in spec:
                required = {"topic", "type"}
            _require(all(_text(spec.get(k)) for k in required), path, f"expected {', '.join(sorted(required))}")
            qos = None if service else spec.setdefault("qos", {})
            if qos is not None:
                qos.setdefault("depth", 1)
                if group == "outputs":
                    qos.setdefault("durability", "volatile")
                    _require(qos["durability"] == "volatile", f"{path}.qos.durability", "command history must be volatile")
            try:
                _endpoint(f"{group}.{alias}", spec, qos, [])
            except AdapterError as exc:
                raise ManifestError(str(exc).replace(f"io.qos.{group}.{alias}", f"{path}.qos")) from exc
            if group != "inputs" or "sensor" in spec:
                continue
            if _is_imu(alias, spec):
                spec["role"] = "imu"
                if spec["type"] == "sensor_msgs/msg/Imu":
                    spec.setdefault("fields", {"stamp": "header.stamp", **{key: key for key in _IMU}})
                fields = spec.get("fields", {})
                _require(_IMU <= fields.keys() and all(isinstance(v, str) and re.fullmatch(
                    r"[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*", v) for v in fields.values()), path, "invalid IMU fields")
                units = spec.setdefault("units", dict(_IMU_UNITS))
                _require(units.get("linear_acceleration") == "m/s^2" and
                         units.get("angular_velocity") in ("rad/s", "deg/s"), path, "invalid IMU units")
                if clocks:
                    _require(clocks.get(alias, clocks.get("imu")) == "ros" and "stamp" in fields,
                             path, "requires ROS clock and stamp field")
            elif spec.get("fields"):
                spec.setdefault("units", {k: v for k, v in _MEASUREMENTS.items() if k in spec["fields"]})


def _digest(value):
    try:
        canonical = json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":"))
    except (TypeError, ValueError, RecursionError) as exc:
        raise ManifestError(f"Cannot fingerprint device profile: {exc}") from exc
    return hashlib.sha256(canonical.encode()).hexdigest()


def _packed(io, raw):
    """Use the direct reader for whole named packets with an IMU.

    Output layouts always use preset order or explicit selectors, regardless
    of the order in the latest feedback message.
    """
    if not io.get("imu") or len(io["inputs"]) != 1:
        return
    alias, spec = next(iter(io["inputs"].items()))
    if "selectors" in spec or spec["topic"] == io["imu"]["topic"]:
        return
    fields = spec["fields"]
    if "name" not in fields or "stamp" not in fields or "joint" in spec or "joints" in raw["inputs"][alias]:
        return
    io.pop("inputs")
    io["qos"]["joint_state"] = spec.pop("qos")
    spec.pop("joints")
    io["joint_state"] = spec


def _source(source):
    doc = deepcopy(source)
    expand_groups(doc)
    check_keys(doc)
    _require(doc.get("io"), "io", "expected device inputs")
    return doc


def compile_manifest(source, path):
    """Derive identities, controls and the device contract from verified project files."""
    doc = _source(source)
    path = Path(path) if path is not None else None
    return _compile(source, doc, path, *resources(path))


def draft_report(source, preset, control_hz):
    """Check the browser's in-memory I/O draft without loading a model or creating a deployment.

    Only return findings. A draft has no verified model identity and must never be
    passed to a live session or used to generate an approval or a recording.
    """
    from botlab._preset_resolution import resolve_preset

    from ..real.graph import describe

    doc = _source(source)
    _require(type(control_hz) is int and control_hz > 0, "control_hz", "expected a positive integer")
    _require(isinstance(preset, dict) and preset.get("jointNames"), "robot.preset",
             "expected an explicit or resolved jointNames list")
    try:
        resolved = resolve_preset(preset, strict=False).effective
    except ValueError as exc:
        raise ManifestError(f"robot.preset: {exc}") from exc
    asset = {"path": "<draft>", "sha256": _digest(["draft", resolved])}
    profile = _compile(source, doc, None, asset, "robot.preset", resolved, control_hz)
    report = describe(profile)
    report["ready"] = profile.ready
    return report


def _compile(source, doc, path, asset, ref, preset, hz):
    raw = doc["io"]
    names = preset["jointNames"]
    rates = {"control_hz": hz}
    if "command_hz" in raw:
        rates["command_hz"] = _positive(raw.pop("command_hz"), "io.command_hz")
        _require(rates["command_hz"] >= hz, "io.command_hz", "must be at least control_hz")
    _require("outputs" not in raw or "command_hz" in rates, "io.command_hz", "required with outputs")
    try:
        _endpoints(raw)
        vendor = compile_routes(raw, names, source["io"])
        limits = resolve_limits(preset)
        curves, check_range = load_simulation_limits(path.parent.parent if path else None, {"": preset})
    except ValueError as exc:
        raise ManifestError(f"{ref}: {exc}") from exc
    except AdapterError as exc:
        raise ManifestError(str(exc)) from exc
    gains = {}
    for key in ("kp", "kd"):
        values = preset.get(key)
        if _finite(values):
            values = [values] * len(names)
        if isinstance(values, list) and len(values) == len(names) and all(map(_finite, values)):
            gains[key] = dict(zip(names, values, strict=True))
    control = ProjectControl(ref, curves, check_range, False, gains if len(gains) == 2 else None)
    cal = doc.get("calibration")
    if cal is not None:
        cal["schema"] = CALIBRATION_SCHEMA
    # Recording identity depends on the resolved model, interface and preset.
    # Calibration has its own content version. A change of device is checked separately.
    identity = _digest([asset, ref, preset, raw, vendor, hz])
    doc.update(
        adapter={"id": "robot-" + asset["sha256"][:16], "version": identity,
                 "interface_version": ADAPTER_INTERFACE_VERSION},
        robot={"model": preset.get("label") if _text(preset.get("label")) else asset["path"],
               "model_asset": asset, "hardware_revision": "unspecified"},
        capabilities={}, joints={"canonical_order": names, "vendor_map": vendor, "groups": {},
                                 "state_space": "joint", "command_space": "joint", "transmission_plugin": "identity"},
        limits={key: limits.get(key) for key in ("position", "velocity", "effort", "gains", "slew")},
        behaviors={"standby": None, "stand": None, "stop": None},
        protection={}, selfcheck=[],
    )
    watchdog = doc.pop("sender_watchdog", {})
    raw["rates"] = rates
    profile = _validate_profile(doc, path=path, control=control)
    data = profile.document
    data["protection"]["sender_watchdog"] = watchdog
    _packed(data["io"], source["io"])
    optional = {"io.clocks", "limits.slew",
                "protection.hal_or_hardware_watchdog", "behaviors.stop", "behaviors.stand",
                "behaviors.standby", "behaviors.hold"}
    pending = ["io.outputs" if k == "io.joint_command" else k
               for k in profile.pending if k not in optional]
    if "outputs" in raw and profile.lifecycle is None:
        pending.append("lifecycle")
    from ..real.graph import describe

    # Also reject conflicts across different kinds of endpoints before handing
    # a project to a device. An absent output is fine for passive inspection.
    try:
        describe(profile)
    except AdapterError as exc:
        raise ManifestError(str(exc)) from exc
    plan = profile.lifecycle
    if plan and plan.damping:
        plan = _bind_damping(plan, source, data, control)
    return replace(profile, pending=tuple(pending), lifecycle=plan)
