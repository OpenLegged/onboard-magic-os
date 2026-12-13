"""Checks specific to recorded hardware samples without simulator buffers."""
from .._errors import AdapterError

_IMU = {"obs-base-ang-vel", "obs-projected-gravity", "obs-imu"}
_MEASURED = _IMU | {"obs-actions", "obs-dof-pos", "obs-dof-vel", "obs-constant", "obs-commands"}


def _requires_simulation(binding):
    kind, config = binding["type"], binding["data"]
    pose = kind == "obs-commands" and config.get("poseVelocityCommand") in (True, "true", 1, "1")
    body = config.get("targetKind") == "body" or config.get("gravityTargetKind") == "body"
    return kind not in _MEASURED or pose or body


def unavailable_observations(bindings, state):
    """Identify sources that cannot contribute telemetry for this recording."""
    return {
        b["nodeId"] for b in bindings
        if _requires_simulation(b) or (state.imu is None and b["type"] in _IMU)
    }


def validate_measurements(model, bindings, layout, state):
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
    if state.imu is None and any(b["type"] in _IMU for b in bindings):
        raise AdapterError("this project requires a measured IMU")
