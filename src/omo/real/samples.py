"""Convert recorded or subscribed ROS messages to calibrated states, without ROS imports."""

from __future__ import annotations

import math

from .._errors import AdapterError
from ..adapter import CALIBRATION_SCHEMA, Manifest
from ..contract import IDLE, ImuSample, InputStatus, JointSample, RobotState
from .graph import INPUTS


def _number(value) -> float:
    if type(value) not in (int, float) or not math.isfinite(value):
        raise AdapterError(f"expected a finite number, got {value!r}")
    return float(value)


def _field(data, path):
    if not isinstance(path, str) or not path:
        raise AdapterError("expected a dotted field name")
    for key in path.split("."):
        if not isinstance(data, dict) or key not in data:
            raise AdapterError(f"message missing field {path}")
        data = data[key]
    return data


def _timestamp(msg, fields):
    value = _field(msg, fields["stamp"])
    if isinstance(value, dict):
        sec, ns = value["sec"], value["nanosec"]
        if type(sec) is not int or type(ns) is not int or not 0 <= ns < 10**9:
            raise AdapterError("invalid ROS stamp")
        value = sec + ns * 1e-9
    return _number(value)


def _scale(unit, expected, alt):
    if unit == expected:
        return 1.0
    if unit == alt:
        return math.pi / 180
    raise AdapterError(f"unsupported unit {unit!r}, expected {expected} or {alt}")


def _joints(msg, spec, layout, calibration):
    fields, units = spec["fields"], spec["units"]
    angle = _scale(units["position"], "rad", "deg")
    speed = _scale(units["velocity"], "rad/s", "deg/s")
    if units["effort"] != "Nm":
        raise AdapterError("effort must be in Nm")
    columns = [fields[key] for key in ("name", "position", "velocity", "effort")]
    if "items" in fields:
        rows = [[_field(item, key) for key in columns] for item in _field(msg, fields["items"])]
    else:
        vectors = [_field(msg, key) for key in columns]
        if not all(isinstance(v, list) for v in vectors):
            raise AdapterError("expected parallel joint arrays")
        rows = list(zip(*vectors, strict=True))
    by_name = {name: (q, dq, tau) for name, q, dq, tau in rows}
    if len(rows) != len(by_name) or set(by_name) != set(layout["vendor_map"].values()):
        raise AdapterError("missing, extra or duplicate vendor joints")
    result = []
    for name in layout["canonical_order"]:
        q, dq, tau = by_name[layout["vendor_map"][name]]
        correction = calibration[name]
        sign, zero = _number(correction["direction"]), _number(correction["zero_rad"])
        if sign not in (-1, 1):
            raise AdapterError(f"{name}: direction must be +1 or -1")
        result.append(JointSample(
            name, _number(sign * (_number(q) * angle - zero)),
            sign * _number(dq) * speed, sign * _number(tau),
        ))
    return tuple(result)


def _vector(value, order="xyz"):
    if isinstance(value, dict):
        value = [value[k] for k in order]
    if not isinstance(value, list) or len(value) != len(order):
        raise AdapterError(f"expected a vector in {order} order")
    return tuple(_number(x) for x in value)


def _quat(value):
    vector = _vector(value, "wxyz")
    norm = math.hypot(*vector)
    if abs(norm - 1.0) > 1e-3:
        raise AdapterError("expected a unit quaternion")
    return tuple(x / norm for x in vector)


def _mul(a, b):
    w, x, y, z = a
    s, i, j, k = b
    return (w*s - x*i - y*j - z*k, w*i + x*s + y*k - z*j,
            w*j - x*k + y*s + z*i, w*k + x*j - y*i + z*s)


def _imu(msg, spec, calibration):
    fields, units = spec["fields"], spec["units"]
    if units["linear_acceleration"] != "m/s^2":
        raise AdapterError("linear acceleration must be in m/s^2")
    scale = _scale(units["angular_velocity"], "rad/s", "deg/s")
    rotation = _quat(calibration["sensor_to_body_wxyz"])
    w, x, y, z = rotation
    inverse = (w, -x, -y, -z)

    def read(name):
        # sensor_msgs/Imu marks a missing estimate with covariance[0] = -1.
        covariance = msg.get(f"{name}_covariance")
        if covariance and covariance[0] == -1:
            raise AdapterError(f"IMU {name} is unavailable")
        return _field(msg, fields[name])

    def rotate(name, bias, factor):
        vector = _vector(read(name))
        corrected = tuple(factor * v - b for v, b in zip(vector, _vector(calibration[bias]), strict=True))
        body = _mul(_mul(rotation, (0, *corrected)), inverse)
        return tuple(_number(v) for v in body[1:])

    return ImuSample(
        _mul(_quat(read("orientation")), inverse),
        rotate("angular_velocity", "gyro_bias_rad_s", scale),
        rotate("linear_acceleration", "accel_bias_m_s2", 1.0),
    )


def map_recording(manifest: Manifest, device_id: str, recording: dict) -> list[RobotState]:
    """Apply the project's device calibration to paired samples on a common ROS clock."""
    try:
        return _map(manifest, device_id, recording)
    except (KeyError, IndexError, TypeError, ValueError, OverflowError, AttributeError) as error:
        raise AdapterError(f"invalid or missing recording, calibration or mapping field: {error}") from error


def _check_capture(recording, io):
    """An inspect snapshot retains its input source and clock-field identity."""
    if "action" not in recording:
        return  # bare offline fixture with raw data
    if (recording["action"] != "inspect" or recording.get("output_enabled") is not False
            or recording.get("graph_checked") is not True):
        raise AdapterError("expected a read-only inspect recording")
    for role in INPUTS:
        expected = io[role]
        matches = [ep for ep in recording["endpoints"] if ep["role"] == role]
        if len(matches) != 1 or len(matches[0].get("observed", [])) != 1:
            raise AdapterError(f"{role}: missing or ambiguous recorded source")
        endpoint = matches[0]
        observed = endpoint["observed"][0]
        if (endpoint["name"] != expected["topic"] or observed["type"] != expected["type"]
                or observed["node"] != expected["node"] or endpoint["direction"] != "read"):
            raise AdapterError(f"{role}: recorded ROS source differs from the profile")
        for key in ("fields", "units"):
            if endpoint.get(key) is not None and endpoint[key] != expected[key]:
                raise AdapterError(f"{role}: recorded {key} differ from the profile")
        source = recording.get("quality", {}).get(role, {}).get("stamp_field")
        if source and source != expected["fields"]["stamp"]:
            raise AdapterError(f"{role}: recorded timestamp source {source} changed")


def _map(manifest, device_id, recording):
    doc, calibration = manifest.document, manifest.calibration
    if not isinstance(device_id, str) or not device_id.strip():
        raise AdapterError("device_id is required")
    if calibration is None:
        raise AdapterError("project calibration is pending")
    if calibration["schema"] != CALIBRATION_SCHEMA:
        raise AdapterError(f"calibration.schema: expected {CALIBRATION_SCHEMA}")
    if calibration["device_id"] != device_id:
        raise AdapterError("calibration: device_id mismatch")
    if (not doc["robot"]["model"] or not doc["adapter"]["id"]
            or not doc["adapter"]["version"] or not doc["adapter"]["interface_version"]):
        raise AdapterError("missing model or adapter identity")
    if recording["device_id"] != device_id or recording["model"] != doc["robot"]["model"]:
        raise AdapterError("recording: device_id or model mismatch")
    if any(recording["adapter"][k] != doc["adapter"][k] for k in ("id", "version")):
        raise AdapterError("recording: adapter id or version mismatch")
    interface = recording["adapter"].get("interface_version")
    if type(interface) is not int or interface != doc["adapter"]["interface_version"]:
        raise AdapterError("recording: adapter interface version mismatch")
    if not isinstance(calibration["version"], str) or not calibration["version"].strip():
        raise AdapterError("missing calibration version")
    if "calibration_version" in recording and recording["calibration_version"] != calibration["version"]:
        raise AdapterError("recording: calibration version mismatch")
    io, layout = doc["io"], doc["joints"]
    _check_capture(recording, io)
    if (layout["state_space"] != "joint" or layout["transmission_plugin"] != "identity"
            or not layout["canonical_order"] or not layout["vendor_map"]):
        raise AdapterError("only explicit joint-space identity transmission is supported")
    if set(layout["canonical_order"]) != set(calibration["joints"]):
        raise AdapterError("calibration must cover exactly the canonical joints")
    if not set(INPUTS).issubset(doc["capabilities"]["sensors"] or ()):
        raise AdapterError("missing required joint_state or imu capability")
    if any(io["clocks"][role] != "ros" for role in INPUTS):
        raise AdapterError("both inputs require a verified common ROS clock")
    age = _number(io["freshness"]["max_age_s"])
    skew = _number(io["freshness"]["max_skew_s"])
    if age <= 0 or skew < 0:
        raise AdapterError("max_age_s must be positive and max_skew_s nonnegative")
    if not isinstance(recording["samples"], list) or not recording["samples"]:
        raise AdapterError("empty or invalid recording")
    states, previous = [], None
    for index, sample in enumerate(recording["samples"], 1):
        received = _number(sample["received_s"])
        stamps = [_timestamp(sample[role], io[role]["fields"]) for role in INPUTS]
        for role, stamp in zip(INPUTS, stamps, strict=True):
            arrival = _number(sample["received_by_role_s"][role]) if "received_by_role_s" in sample else received
            if stamp <= 0 or not stamp <= arrival <= received or received - stamp > age:
                field = io[role]["fields"]["stamp"]
                raise AdapterError(f"sample {index} {role}.{field}: stale, unset or future stamp")
        current = (*stamps, received)
        if previous and any(t <= old for t, old in zip(current, previous, strict=True)):
            raise AdapterError(f"sample {index}: repeated or out-of-order stamp")
        if max(stamps) - min(stamps) > skew:
            raise AdapterError(f"sample {index}: excessive sensor skew")
        previous = current
        states.append(RobotState(
            target_id=device_id, generation=1, sequence=index, stamp=stamps[0], status=IDLE,
            joints=_joints(sample["joint_state"], io["joint_state"], layout, calibration["joints"]),
            inputs=tuple(InputStatus(role, True) for role in INPUTS),
            imu=_imu(sample["imu"], io["imu"], calibration["imu"]),
        ))
    return states
