"""Bind the project's active presets and range override to its MuJoCo physics.

The SDK executes nested ``limits`` itself. The substep hook remains for
simulation projects that declare only the original top-level motor curves.
"""
from __future__ import annotations

import warnings

from botlab.compat import zip

from .._errors import AdapterError
from ..torque_speed import load_simulation_limits
from .commands import control_units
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
    high)`` or ``None`` for a slot without a legacy torque curve.
    Each substep, the actuator's request is clipped at the velocity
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
        for index, drive in enumerate(drives):
            if drive is None:
                continue
            dof, curve, low, high = drive
            data.ctrl[index] = curve.clip(float(request[index]), float(data.qvel[dof]), low, high)


def _with_pd_bounds(drives, prepared):
    """Intersect model and command limits in actuator order, including partial PD."""
    indices = prepared.ctrl_indices
    if indices is None:
        indices = range(len(drives))
    result = list(drives)
    for index, low, high in zip(indices, prepared.effort_min, prepared.effort_max, strict=True):
        if drives[index] is None:
            continue
        dof, curve, lower, upper = drives[index]
        result[index] = (dof, curve, max(lower, float(low)), min(upper, float(high)))
    return result


def _drives(physics, curves, mujoco):
    """Bind configured curves to actuator and velocity slots once per model."""
    model = physics.model
    # Other projects may have unnamed actuators or arbitrary transmissions.
    joints, _ = read_joints(mujoco, model)
    if list(curves) != sorted(joints.keys() & curves.keys(), key=lambda name: joints[name][0].qpos):
        raise AdapterError("torqueSpeed requires jointNames to match the simulated joints in native joint order")
    drives = [None] * model.nu
    for name, curve in curves.items():
        entry, limits = joints[name]
        mode, scale = control_units(mujoco, model, entry.actuator)
        if mode != "effort":
            warnings.warn(f"{name}: native servos do not apply legacy torqueSpeed", stacklevel=2)
            continue
        # The original hook clips raw ctrl as joint torque. Geared motors use
        # the SDK's unit conversion via the explicitly nested curve instead.
        if scale != 1:
            raise AdapterError(f"{name}: legacy torqueSpeed requires a direct joint torque motor, "
                               "use limits.torqueSpeed for a geared motor")
        low, high = curve.bounds(0.0) if limits.effort is None else curve.bounds(
            0.0, limits.effort.low, limits.effort.high
        )
        drives[entry.actuator] = (entry.dof, curve, low, high)
    return tuple(drives)


def install(physics, project, robots) -> tuple[dict | None, bool]:
    """Check every robot's ``jointNames``, load the project's ``torqueSpeed``
    curves and register the limiter. ``robots`` are the robot resources of the
    project's manifest. Returns ``(torque_speed, limit_pd_target_to_joint_range)``
    — the curves by simulated joint name, or ``None`` without any."""
    import mujoco

    presets = {}
    for resource in robots:
        config = resource.get("config") or {}
        if "jointNames" in config and config.get("actionDimension"):
            check_joint_names(physics, mujoco, str(resource["id"]), config["jointNames"])
        presets[physics.robot_scope(str(resource["id"]))["name_prefix"]] = config
    curves, check_range = load_simulation_limits(project, presets)
    if any("limits" in config for config in presets.values()):
        physics.set_pd_target_range_check(check_range)
    legacy = {prefix + name: curves[prefix + name] for prefix, config in presets.items()
              if "torqueSpeed" in config and "torqueSpeed" not in config.get("limits", {})
              for name in config["jointNames"]}
    if legacy:
        drives = _drives(physics, legacy, mujoco)
        if any(drives):
            physics.set_substep_limiter(TorqueLimiter(drives))
    return curves, check_range
