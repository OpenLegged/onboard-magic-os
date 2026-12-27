"""Checks specific to recorded hardware samples without simulator buffers."""
from .._errors import AdapterError
from ..contract import _finite_column

_IMU = {"obs-base-ang-vel", "obs-projected-gravity", "obs-imu"}
_MEASURED = _IMU | {"obs-actions", "obs-dof-pos", "obs-dof-vel", "obs-constant", "obs-commands"}


def _named_sensor(binding):
    return binding["type"] == "obs-mujoco-query" and binding["data"].get("query") == "sensor.data"


def _requires_simulation(binding):
    kind, config = binding["type"], binding["data"]
    pose = kind == "obs-commands" and config.get("poseVelocityCommand") in (True, "true", 1, "1")
    body = config.get("targetKind") == "body" or config.get("gravityTargetKind") == "body"
    return (kind not in _MEASURED and not _named_sensor(binding)) or pose or body


def unavailable_observations(bindings, state):
    """Identify sources that cannot contribute telemetry for this recording."""
    measurements = state.measurements
    if measurements is not None and not isinstance(measurements, dict):
        raise AdapterError("expected named hardware measurements")
    return {
        b["nodeId"] for b in bindings
        if _requires_simulation(b) or (state.imu is None and b["type"] in _IMU)
        or (_named_sensor(b) and b["data"].get("target") not in (measurements or {}))
    }


def sensor_sizes(bindings):
    """Bind only explicit whole-sensor reads. Hardware need not have a simulated counterpart."""
    sizes = {}
    for binding in bindings:
        if not _named_sensor(binding):
            continue
        config = binding["data"]
        name, size = config.get("target"), config.get("dim")
        if (not isinstance(name, str) or not name.strip() or type(size) is not int or size <= 0
                or config.get("start", 0) != 0 or config.get("length", size) != size
                or sizes.get(name, size) != size):
            raise AdapterError(f"invalid measured sensor.data layout for {name!r}")
        sizes[name] = size
    return sizes


def validate_vectors(measurements, sizes):
    if measurements is None:
        measurements = {}
    if not isinstance(measurements, dict):
        raise AdapterError("expected named hardware measurements")
    if missing := sizes.keys() - measurements.keys():
        raise AdapterError("missing measured observations: sensor.data " + ", ".join(sorted(missing)))
    for name, vector in measurements.items():
        if (not isinstance(name, str) or not name.strip() or not isinstance(vector, tuple)
                or not vector or not _finite_column(vector)):
            raise AdapterError(f"invalid measured sensor.data values for {name!r}")
        if name in sizes and len(vector) != sizes[name]:
            raise AdapterError(f"measured sensor.data {name!r} requires {sizes[name]} values")


def validate_measurements(model, bindings, layout):
    """Check the selected graph and model once. Return whether it needs IMU samples."""
    import mujoco

    missing = []
    for i in range(model.njnt):
        if i == 0 and model.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE:
            continue
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
        if name not in layout:
            missing.append(name or f"joint {i}")
    if missing:
        raise AdapterError("missing measured passive joints: " + ", ".join(missing))

    unmeasured = [
        b["data"].get("query") or b["type"] for b in bindings if _requires_simulation(b)
    ]
    if unmeasured:
        raise AdapterError("missing measured observations: " + ", ".join(unmeasured))
    return any(b["type"] in _IMU for b in bindings)
