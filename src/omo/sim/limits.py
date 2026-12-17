"""What OMO adds to the project's own MuJoCo physics: preset checks and limits.

The physics adapter is botlab-python's (``MujocoPhysics`` behind
``open_headless``). Two things a project declares in its robot presets are
OMO's and not BotLab's, so OMO attaches them here instead of in the adapter:

- ``jointNames`` must name the simulated joints, in their native order;
- ``torqueSpeed`` curves: every physics substep, what reaches an actuator is
  clipped to the joint's torque-speed envelope at its measured velocity. The
  hook is botlab-python's ``set_substep_limiter``, so the adapter is not
  subclassed and ``botlab run`` (botlab-python's own CLI) does not limit.

Only entry points that open a project through ``CompiledProject`` get either.
"""
from __future__ import annotations

from botlab.compat import zip

from .._errors import AdapterError
from ..contract import EFFORT
from ..torque_speed import load_simulation_limits
from .mujoco_adapter import read_joints


def check_joint_names(physics, mujoco, robot_id, names):
    """``jointNames`` describe sensor slots, which can differ from actuator order."""
    layout = physics.robot_layout(robot_id)
    model, prefix = physics.model, layout["name_prefix"]
    if (not isinstance(names, list) or len(names) != layout["dimension"]
            or not all(isinstance(name, str) and name.strip() for name in names)):
        raise AdapterError(f"{robot_id}.jointNames must contain one joint name per actionDimension")
    for index, name in enumerate(names):
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, prefix + name)
        if (joint < 0 or model.jnt_qposadr[joint] != layout["qpos_offset"] + index
                or model.jnt_dofadr[joint] != layout["qvel_offset"] + index):
            raise AdapterError(f"{robot_id}.jointNames[{index}] does not match native joint order")


class TorqueLimiter:
    """The per-substep executor limiter botlab-python calls before ``mj_step``.

    ``drives`` has one entry per actuator of the model: ``(dof, curve, low,
    high)``. Each substep, the actuator's request is clipped at the velocity
    of its joint's dof, read from the whole-model ``qvel`` the command carries.
    """

    def __init__(self, drives):
        self.drives = tuple(drives)

    def __call__(self, command):
        drives = self.drives
        prepared = command.substep_pd
        if prepared is not None:
            drives = _with_pd_bounds(drives, prepared)
        data, request = command.data, command.command
        for index, (dof, curve, low, high) in enumerate(drives):
            data.ctrl[index] = curve.clip(float(request[index]), float(data.qvel[dof]), low, high)


def _with_pd_bounds(drives, prepared):
    """Intersect model and command limits in actuator order, including partial PD."""
    indices = prepared.ctrl_indices
    if indices is None:
        indices = range(len(drives))
    result = list(drives)
    for index, low, high in zip(indices, prepared.effort_min, prepared.effort_max, strict=True):
        dof, curve, lower, upper = drives[index]
        result[index] = (dof, curve, max(lower, float(low)), min(upper, float(high)))
    return result


def _drives(physics, project, presets, mujoco):
    """Bind configured curves to actuator and velocity slots once per model."""
    curves, check_range = load_simulation_limits(project, presets)
    if curves is None:
        return None, (), check_range
    model = physics.model
    # Other projects may have unnamed actuators or arbitrary transmissions.
    joints, modes = read_joints(mujoco, model)
    if EFFORT not in modes or len(joints) != model.nu:
        raise AdapterError("torqueSpeed requires direct joint torque motors")
    if list(curves) != sorted(joints, key=lambda name: joints[name][0].qpos):
        raise AdapterError("torqueSpeed requires jointNames to match the simulated joints in native joint order")
    drives = [None] * model.nu
    for name, (entry, limits) in joints.items():
        curve = curves[name]
        low, high = curve.bounds(0.0) if limits.effort is None else curve.bounds(
            0.0, limits.effort.low, limits.effort.high
        )
        drives[entry.actuator] = (entry.dof, curve, low, high)
    return curves, tuple(drives), check_range


def install(physics, project, robots) -> tuple[dict | None, bool]:
    """Check every robot's ``jointNames``, load the project's ``torqueSpeed``
    curves and register the limiter. ``robots`` are the robot resources of the
    project's manifest. Returns ``(torque_speed, limit_pd_target_to_joint_range)``
    — the curves by simulated joint name, or ``None`` without any."""
    import mujoco

    presets = {}
    for resource in robots:
        config = resource.get("config") or {}
        if "jointNames" in config and "actionDimension" in config:
            check_joint_names(physics, mujoco, str(resource["id"]), config["jointNames"])
        presets[physics.robot_scope(str(resource["id"]))["name_prefix"]] = config
    curves, drives, check_range = _drives(physics, project, presets, mujoco)
    if drives:
        physics.set_substep_limiter(TorqueLimiter(drives))
    return curves, check_range
