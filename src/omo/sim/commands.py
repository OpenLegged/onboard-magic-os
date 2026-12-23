"""Joint command limits shared by OMO output layouts and simulated receivers."""

from __future__ import annotations

import math
from ctypes import c_float
from dataclasses import dataclass, replace

from botlab.compat import ulp

from .._errors import AdapterError
from ..contract import (
    EFFORT,
    POSITION_PD,
    Effort,
    JointLimits,
    MujocoCtrl,
    Range,
    _check_target,
    _malformed_target,
    _outside,
)
from ..torque_speed import preset_limits


def control_units(mujoco, model, slot, version):
    """Use the SDK's per-actuator conversion for both graph and wire checks."""
    from botlab._runtime._limits import _control_units

    try:
        return _control_units(model, mujoco, slot, version)
    except ValueError as exc:
        raise AdapterError(f"actuator {slot}: expected a direct joint torque motor or supported native servo") from exc


def endpoint(value, span):
    """Recover a bound rounded outwards by a float32 controller, with no extra tolerance."""
    if span is None or span.low <= value <= span.high or not math.isfinite(value):
        return value
    bound = span.low if value < span.low else span.high
    return bound if value == c_float(bound).value else value


@dataclass(frozen=True)
class PresetLimits:
    """Static ranges and rates keyed by the joint's full name in the scene."""

    joints: dict[str, JointLimits]
    slew: dict[str, float]
    units: dict[str, tuple[str, float]]

    def checked(self, name, target):
        """Apply endpoint recovery only to controller values, never raw external frames."""
        bounds = self.joints.get(name)
        if bounds is None:
            return target
        if isinstance(target, MujocoCtrl):
            field, scale = self.units[name]
            span = getattr(bounds, field)
            value = endpoint(target.ctrl * scale, span)
            if not math.isfinite(value):
                raise AdapterError(f"joint {name!r}: non-finite {field} reference")
            if problem := _outside(name, f"limits.{field}", value, span):
                raise AdapterError(problem)
            return target
        if isinstance(target, Effort):
            mode = EFFORT
            tau = endpoint(target.tau, bounds.effort)
            if tau != target.tau:
                target = Effort(tau)
        else:
            mode = POSITION_PD
            kp, kd = endpoint(target.kp, bounds.kp), endpoint(target.kd, bounds.kd)
            low, high = endpoint(target.tau_min, bounds.effort), endpoint(target.tau_max, bounds.effort)
            if (kp, kd, low, high) != (target.kp, target.kd, target.tau_min, target.tau_max):
                target = replace(target, kp=kp, kd=kd, tau_min=low, tau_max=high)
        problem = _malformed_target(mode, name, target) or _check_target(name, target, bounds)
        if problem:
            raise AdapterError(problem)
        return target


def bind_limits(physics, robots, check_range):
    """A resource can omit limits even when another robot declares them."""
    import mujoco

    from .mujoco_adapter import read_joints

    joints, slew, units = {}, {}, {}
    for robot in robots:
        config = robot.get("config") or {}
        limits = preset_limits(config)
        if not limits:
            continue
        prefix = physics.robot_scope(str(robot["id"]))["name_prefix"]
        entries, _ = read_joints(mujoco, physics.model, names={prefix + n for n in config["jointNames"]})
        ranges = {key: limits[key] for key in ("position", "velocity", "effort") if key in limits}
        if not check_range:
            ranges.pop("position", None)
        gains = limits.get("gains", {})
        ranges.update({key: gains[key] for key in ("kp", "kd") if key in gains})
        for name in config["jointNames"]:
            joint = prefix + name
            if joint in joints:
                raise AdapterError(f"limits: duplicate simulated joint {joint!r}")
            if joint not in entries:
                raise AdapterError(f"limits: no actuator for simulated joint {joint!r}")
            units[joint] = control_units(
                mujoco, physics.model, entries[joint][0].actuator, config.get("presetVersion", 1),
            )
            joints[joint] = JointLimits(**{
                key: Range(*values[name]) for key, values in ranges.items() if values[name] is not None
            })
            if "slew" in limits:
                slew[joint] = limits["slew"][name]
    return PresetLimits(joints, slew, units) if joints else None


class Slew:
    """Remember accepted references, never the motor's clipped torque or measured state."""

    def __init__(self, preset):
        self.rates = preset.slew if preset else None
        self._units = preset.units if preset else None
        self.reset()

    def reset(self):
        self._previous = {}

    def accept(self, targets, now):
        """Check all joints before updating any, once per new policy command."""
        if not self.rates:
            return
        changes = {}
        for name, target in targets:
            rate = self.rates.get(name)
            if rate is None:
                continue
            if isinstance(target, MujocoCtrl):
                field, scale = self._units[name]
                value = target.ctrl * scale
            else:
                field = "tau" if isinstance(target, Effort) else "q_des"
                value = getattr(target, field)
            previous = self._previous.get(name)
            if previous is not None:
                last_field, last, stamp = previous
                if last_field != field:
                    raise AdapterError(f"joint {name!r}: reset before changing slew limit units")
                delta, elapsed = abs(value - last), now - stamp
                # Timestamp subtraction can put an exact boundary a few ulps outside.
                tolerance = 2 * (ulp(now) + ulp(stamp)) * rate
                if (elapsed < 0 or not math.isfinite(delta)
                        or (elapsed == 0 and delta != 0)
                        or delta > rate * elapsed + tolerance + 2 * ulp(delta)):
                    raise AdapterError(
                        f"joint {name!r}: {field} changed by {delta:g} in {elapsed:g} s, "
                        f"exceeds slew limit {rate:g}/s"
                    )
            changes[name] = field, value, now
        self._previous.update(changes)
