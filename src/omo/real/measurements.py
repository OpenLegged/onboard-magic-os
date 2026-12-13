"""Checks specific to recorded hardware samples without simulator buffers."""
from .._errors import AdapterError

_IMU = {"obs-base-ang-vel", "obs-projected-gravity", "obs-imu"}
_MEASURED = _IMU | {"obs-actions", "obs-dof-pos", "obs-dof-vel", "obs-constant", "obs-commands"}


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

    unmeasured = []
    for binding in bindings:
        kind, config = binding["type"], binding["data"]
        pose = kind == "obs-commands" and config.get("poseVelocityCommand") in (True, "true", 1, "1")
        body = config.get("targetKind") == "body" or config.get("gravityTargetKind") == "body"
        if kind not in _MEASURED or pose or body:
            unmeasured.append(config.get("query") or kind)
    if unmeasured:
        raise AdapterError("missing measured observations: " + ", ".join(unmeasured))
    if state.imu is None and any(b["type"] in _IMU for b in bindings):
        raise AdapterError("this project requires a measured IMU")
