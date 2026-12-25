"""Convert recorded or subscribed ROS messages to calibrated states, without ROS imports."""

from __future__ import annotations

import math
from itertools import chain
from operator import is_, itemgetter

from botlab.compat import zip

from .._errors import AdapterError
from ..adapter import CALIBRATION_SCHEMA, Manifest
from ..contract import IDLE, ImuSample, InputStatus, JointSample, RobotState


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


def _joints(msg, spec, layout, calibration, *, raw=False):
    return _python_joints(msg, spec, layout, calibration, raw=raw)


def _python_joints(msg, spec, layout, calibration, *, raw=False):
    """Portable implementation and exact diagnostics for unsupported or invalid input."""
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
        if raw:
            result.append(JointSample(name, _number(q) * angle, _number(dq) * speed, _number(tau)))
            continue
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


def _mount(calibration):
    rotation = _quat(calibration["sensor_to_body_wxyz"])
    w, x, y, z = rotation
    return (rotation, (w, -x, -y, -z),
            _vector(calibration["gyro_bias_rad_s"]), _vector(calibration["accel_bias_m_s2"]))


def _imu_values(msg, fields):
    def read(name):
        path = fields[name]
        value = _field(msg, path)
        parent = path.rpartition(".")[0]
        packets = (msg, _field(msg, parent)) if parent else (msg,)
        for packet in packets:
            covariance = packet.get(f"{name}_covariance")
            if covariance and covariance[0] == -1:
                raise AdapterError(f"IMU {name} is unavailable")
        return value

    return (_quat(read("orientation")), _vector(read("angular_velocity")), _vector(read("linear_acceleration")))


def _imu(msg, spec, calibration, *, raw=False, mount=None, values=None):
    units = spec["units"]
    if units["linear_acceleration"] != "m/s^2":
        raise AdapterError("linear acceleration must be in m/s^2")
    scale = _scale(units["angular_velocity"], "rad/s", "deg/s")
    orientation, angular, linear = values or _imu_values(msg, spec["fields"])
    if raw:
        return ImuSample(orientation, tuple(v * scale for v in angular), linear)
    rotation, inverse, gyro, accel = mount or _mount(calibration)

    def rotate(vector, bias, factor):
        corrected = tuple(factor * v - b for v, b in zip(vector, bias, strict=True))
        body = _mul(_mul(rotation, (0, *corrected)), inverse)
        return tuple(_number(v) for v in body[1:])

    return ImuSample(_mul(orientation, inverse), rotate(angular, gyro, scale), rotate(linear, accel, 1.0))


class LiveSample(dict):
    """Port-local sensor generations. Only the raw fields are part of a recording."""

    __slots__ = ("cache", "joint_sequence", "imu_sequence", "measurements")

    def __init__(self, data, entries, cache):
        super().__init__(data)
        self.joint_sequence = entries["joint_state"][3]
        self.imu_sequence = entries["imu"][3] if "imu" in entries else None
        self.cache = cache
        self.measurements = data.get("measurements")


class LiveMapping:
    """Keep one immutable conversion per subscription. Never cache freshness or health."""

    def __init__(self, manifest, device_id=None):
        self.manifest = manifest
        self.device_id = device_id
        self.layout = _layout(manifest, device_id) if device_id is not None else None
        self._joints = self._imu = None
        self._mount = _mount(manifest.calibration["imu"]) if "imu" in manifest.input_roles else None
        self.inputs = tuple(InputStatus(role, True) for role in manifest.input_roles)
        fields = manifest.document["io"]["joint_state"]["fields"]
        columns = tuple(fields[k] for k in ("name", "position", "velocity", "effort"))
        self._columns = columns
        self._row = itemgetter(*columns) if all("." not in k for k in columns) else None

    def measured(self, sample, stamp, now):
        """Map the native receiver's verified pair without building a recording."""
        raw, roles, io, layout, _ = self.layout
        calibration = self.manifest.calibration
        stamps = sample_times(self.manifest, sample)
        if not self.manifest.receipt_clock:
            now = stamp["sec"] + stamp["nanosec"] * 1e-9
        corrections = None if raw else calibration["joints"]
        joints = _joints(sample["joint_state"], io["joint_state"], layout, corrections, raw=raw)
        imu = self.imu(sample, io["imu"], calibration["imu"]) if "imu" in roles else None
        state = RobotState(self.device_id, 1, 1, stamps[0], IDLE, joints, self.inputs, imu,
                           measurements=sample.get("measurements"))
        return state, sample["joint_state"], stamps, now - min(stamps)

    def _joint_values(self, msg, fields):
        # ROS dictionaries are mutable. Snapshot only the mapped scalar fields,
        # never the raw message or a list shared with a previous tick.
        if "items" in fields:
            rows = _field(msg, fields["items"])
            if self._row:
                return tuple(map(self._row, rows))
            return tuple(tuple(_field(row, col) for col in self._columns) for row in rows)
        values = tuple(_field(msg, col) for col in self._columns)
        if not all(isinstance(value, list) for value in values):
            raise AdapterError("expected parallel joint arrays")
        return tuple(map(tuple, values))

    def joints(self, sample, spec, layout, calibration, *, raw):
        msg = sample["joint_state"]
        values = self._joint_values(msg, spec["fields"])
        old = self._joints
        # Raw fields need exact identity since False == 0 and -0.0 == 0.0.
        if (old and old[0] == sample.joint_sequence and old[1] == values
                and all(map(is_, chain.from_iterable(old[1]), chain.from_iterable(values)))):
            return old[2]
        result = _joints(msg, spec, layout, calibration, raw=raw)
        self._joints = sample.joint_sequence, values, result
        return result

    def imu(self, sample, spec, calibration):
        msg = sample["imu"]
        values = _imu_values(msg, spec["fields"])
        old = self._imu
        if old and old[0] == sample.imu_sequence and old[1] == values:
            return old[2]
        result = _imu(msg, spec, calibration, mount=self._mount, values=values)
        self._imu = sample.imu_sequence, values, result
        return result


def map_recording(manifest: Manifest, device_id: str, recording: dict) -> list[RobotState]:
    """Apply the project's device calibration to paired samples on a common ROS clock."""
    try:
        return _map(manifest, device_id, recording)
    except (KeyError, IndexError, TypeError, ValueError, OverflowError, AttributeError) as error:
        raise AdapterError(f"invalid or missing recording, calibration or mapping field: {error}") from error


def sample_times(manifest, sample):
    io = manifest.document["io"]
    if manifest.receipt_clock:
        return tuple(_number(sample["received_by_role_s"][role]) for role in manifest.input_roles)
    return tuple(_timestamp(sample[role], io[role]["fields"]) for role in manifest.input_roles)


def _check_capture(recording, io, roles, physical=None):
    """An inspect snapshot retains its input source and clock-field identity."""
    from .graph import matches_source

    if "action" not in recording:
        return  # bare offline fixture with raw data
    if (recording["action"] != "inspect" or recording.get("output_enabled") is not False
            or recording.get("graph_checked") is not True):
        raise AdapterError("expected a read-only inspect recording")
    for role in roles:
        expected = physical[role] if physical and role in physical else io[role]
        matches = [ep for ep in recording["endpoints"] if ep["role"] == role]
        if len(matches) != 1 or len(matches[0].get("observed", [])) != 1:
            raise AdapterError(f"{role}: missing or ambiguous recorded source")
        endpoint = matches[0]
        observed = endpoint["observed"][0]
        if (endpoint["name"] != expected["topic"] or observed["type"] != expected["type"]
                or not matches_source(expected, observed) or endpoint["direction"] != "read"):
            raise AdapterError(f"{role}: recorded ROS source differs from the profile")
        if "bindings" in expected:
            if (endpoint.get("bindings") != expected["bindings"]
                    or endpoint.get("shared_imu") != expected.get("shared_imu")):
                raise AdapterError(f"{role}: recorded input bindings differ from the profile")
            continue
        for key in ("fields", "units"):
            if endpoint.get(key) is not None and endpoint[key] != expected[key]:
                raise AdapterError(f"{role}: recorded {key} differ from the profile")
        source = recording.get("quality", {}).get(role, {}).get("stamp_field")
        if source and source != expected["fields"]["stamp"]:
            raise AdapterError(f"{role}: recorded timestamp source {source} changed")


def _layout(manifest, device_id):
    doc, calibration = manifest.document, manifest.calibration
    if not isinstance(device_id, str) or not device_id.strip():
        raise AdapterError("device_id is required")
    raw = manifest.permits_sensor_coordinates(device_id)
    roles = manifest.input_roles
    if calibration is None and not raw:
        raise AdapterError("project calibration is pending")
    if not raw and calibration["schema"] != CALIBRATION_SCHEMA:
        raise AdapterError(f"calibration.schema: expected {CALIBRATION_SCHEMA}")
    if not raw and calibration["device_id"] != device_id:
        raise AdapterError("calibration: device_id mismatch")
    if (not doc["robot"]["model"] or not doc["adapter"]["id"]
            or not doc["adapter"]["version"] or not doc["adapter"]["interface_version"]):
        raise AdapterError("missing model or adapter identity")
    version = (calibration or {}).get("version")
    if not raw and (not isinstance(version, str) or not version.strip()):
        raise AdapterError("missing calibration version")
    io, layout = doc["io"], doc["joints"]
    if (layout["state_space"] != "joint" or layout["transmission_plugin"] != "identity"
            or not layout["canonical_order"] or not layout["vendor_map"]):
        raise AdapterError("only explicit joint-space identity transmission is supported")
    if not raw and set(layout["canonical_order"]) != set(calibration["joints"]):
        raise AdapterError("calibration must cover exactly the canonical joints")
    if not set(roles).issubset(doc["capabilities"]["sensors"] or ()):
        raise AdapterError("missing required joint_state or imu capability")
    if not manifest.receipt_clock and any(io["clocks"][role] != "ros" for role in roles):
        raise AdapterError("both inputs require a verified common ROS clock")
    return raw, roles, io, layout, version


def _map(manifest, device_id, recording):
    doc, calibration = manifest.document, manifest.calibration
    raw, roles, io, layout, version = _layout(manifest, device_id)
    if recording["device_id"] != device_id or recording["model"] != doc["robot"]["model"]:
        raise AdapterError("recording: device_id or model mismatch")
    if any(recording["adapter"][k] != doc["adapter"][k] for k in ("id", "version")):
        raise AdapterError("recording: adapter id or version mismatch")
    interface = recording["adapter"].get("interface_version")
    if type(interface) is not int or interface != doc["adapter"]["interface_version"]:
        raise AdapterError("recording: adapter interface version mismatch")
    if "calibration_version" in recording and recording["calibration_version"] != version:
        raise AdapterError("recording: calibration version mismatch")
    mapping = physical = None
    captured = roles
    if not isinstance(recording["samples"], list) or not recording["samples"]:
        raise AdapterError("empty or invalid recording")
    first = recording["samples"][0]
    local = ("action" not in recording and len(recording["samples"]) == 1
             and isinstance(first, LiveSample) and first.cache.manifest is manifest)
    # The live port has already assembled the sample from its compiled map.
    # Offline samples and discovery snapshots always verify their own sources.
    if "inputs" in io and not local:
        from .mapped_inputs import InputMap, input_endpoints

        physical = input_endpoints(io, manifest.live_mode == "calibration")
        mapping = InputMap([dict(role=k, direction="read", **v) for k, v in physical.items()],
                           layout["vendor_map"])
        captured = tuple(physical) if mapping.imu_source is not None else (*physical, *roles[1:])
    if "action" in recording:
        if mapping and recording.get("vendor_map") != layout["vendor_map"]:
            raise AdapterError("recorded vendor_map differs from the profile")
        _check_capture(recording, io, captured, physical)
    states, previous, progress = [], None, {}
    for index, sample in enumerate(recording["samples"], 1):
        measurements = sample.measurements if local else None
        if mapping:
            # Reconstruct the joint columns from the recorded physical
            # packets. Never trust an edited cached aggregate in a replay.
            received_at = {k: _number(v) for k, v in sample["source_received_s"].items()}
            if set(received_at) != set(physical) or set(sample["sources"]) != set(physical):
                raise AdapterError("missing or unexpected recorded input")
            joint, measurements, markers = mapping.assemble(
                sample["sources"], received_at, receipt=manifest.receipt_clock,
                previous=progress,
            )
            if any(v <= progress.get(k, 0) for k, v in markers.items()):
                raise AdapterError("repeated or out-of-order mapped stamp")
            progress = markers
            if (joint != sample["joint_state"] or max(received_at.values()) > sample["received_s"]
                    or min(received_at.values()) != sample["received_by_role_s"]["joint_state"]):
                raise AdapterError("inconsistent mapped input snapshot")
            if mapping.imu_source is not None:
                source = mapping.imu_source
                if (sample["imu"] != sample["sources"][source]
                        or sample["received_by_role_s"]["imu"] != received_at[source]):
                    raise AdapterError("inconsistent shared IMU snapshot")
        received = _number(sample["received_s"])
        stamps = sample_times(manifest, sample)
        publications = []
        for role, stamp in zip(roles, stamps, strict=True):
            arrival = _number(sample["received_by_role_s"][role]) if "received_by_role_s" in sample else received
            if stamp <= 0 or not stamp <= arrival <= received:
                field = "receipt" if manifest.receipt_clock else io[role]["fields"]["stamp"]
                raise AdapterError(f"sample {index} {role}.{field}: unset or future stamp")
            path = io[role]["fields"].get("publish_stamp")
            if manifest.receipt_clock and path:
                published = _timestamp(sample[role], {"stamp": path})
                if published <= 0:
                    raise AdapterError(f"sample {index} {role}.{path}: unset publication stamp")
                publications.append(published)
        current = (*stamps, *publications, received)
        if previous and any(t <= old for t, old in zip(current, previous, strict=True)):
            raise AdapterError(f"sample {index}: repeated or out-of-order stamp")
        previous = current
        corrections = None if raw else calibration["joints"]
        if isinstance(sample, LiveSample) and sample.cache.manifest is manifest:
            inputs = sample.cache.inputs
            joints = sample.cache.joints(sample, io["joint_state"], layout, corrections, raw=raw)
            imu = sample.cache.imu(sample, io["imu"], calibration["imu"]) if "imu" in roles else None
        else:
            inputs = tuple(InputStatus(role, True) for role in roles)
            joints = _joints(sample["joint_state"], io["joint_state"], layout, corrections, raw=raw)
            imu = _imu(sample["imu"], io["imu"], calibration["imu"]) if "imu" in roles else None
        states.append(RobotState(
            target_id=device_id, generation=1, sequence=index, stamp=stamps[0], status=IDLE,
            joints=joints, imu=imu, inputs=inputs, measurements=measurements or None,
        ))
    return states
