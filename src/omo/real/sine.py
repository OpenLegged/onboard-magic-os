"""Measured-origin, single-joint calibration. Writes go through the normal Sender."""

from __future__ import annotations

import math

from .._errors import AdapterError, AuthorityError
from ..contract import POSITION_PD, CommandFrame, PositionPd, Range, RobotState, _number
from .proposals import _gain_limits, _limit, _position_limit, _velocity_limit
from .supervisor import Supervisor
from .timing import command_deadline


def _require(condition, message):
    if not condition:
        raise AdapterError(f"calibration: {message}")


def _within(value, bounds, name, field):
    _require(_number(value), f"{name}: invalid {field}")
    if bounds is not None:
        _require(bounds.low <= value <= bounds.high, f"{name}: {field} outside [{bounds.low}, {bounds.high}]")


def calibration_gains(manifest):
    """Use an explicit holding profile or the preset's native joint gains."""
    doc = manifest.document
    names = doc["joints"]["canonical_order"]
    _require(names, "missing canonical joint order")
    _require(POSITION_PD in manifest.controller_modes
             and all("position" in fields for fields in manifest.joint_output_fields.values()),
             "position_pd calibration requires a position output for every joint")
    gains = doc["behaviors"].get("hold")
    if gains is None:
        source = "robot.preset"
        gains = manifest.control.preset_gains if manifest.control else None
        _require(gains, "expected kp and kd in robot.preset or behaviors.hold")
    else:
        source = "behaviors.hold"
        _require(gains.get("mode") == POSITION_PD, "behaviors.hold.mode must be position_pd")
    limits = _gain_limits(manifest)
    for key in ("kp", "kd"):
        values = gains.get(key)
        _require(isinstance(values, dict) and values.keys() == set(names), f"{source}.{key} must cover all joints")
        for name, value in values.items():
            bounds = limits[name].get(key)
            _within(value, bounds, name, key)
            _require(value > 0 if key == "kp" else value >= 0,
                     f"{name}: expected positive kp and nonnegative kd")
    return {"kp": gains["kp"], "kd": gains["kd"]}


def calibration_velocity_limits(manifest):
    """Preflight feedback bounds for the selected joint and every held joint."""
    calibration = manifest.document.get("calibration") or {}
    maximum = calibration.get("sine_max_velocity")
    if maximum is not None:
        device = calibration.get("device_id")
        _require(device and device == manifest.live_device, "sine_max_velocity requires a matching device_id")
    result = {}
    for name in manifest.document["joints"]["canonical_order"]:
        velocity = _velocity_limit(manifest, name)
        if maximum is not None:
            cap = maximum.get(name) if isinstance(maximum, dict) else maximum
            _require(_number(cap) and cap > 0, f"{name}: invalid sine_max_velocity")
            velocity = (Range(-cap, cap) if velocity is None else
                        Range(max(-cap, velocity.low), min(cap, velocity.high)))
        _require(velocity is not None, f"{name}: provide calibration.sine_max_velocity or limits.velocity")
        _within(0, velocity, name, "hold velocity")
        result[name] = velocity
    return result


class Sine:
    """One session. Only the selected joint has a time-varying position target."""

    def __init__(self, manifest, settings):
        _require(isinstance(settings, dict) and settings.keys() == {"joint", "amplitude", "frequency", "duration"},
                 "expected joint, amplitude, frequency and duration")
        for key in ("amplitude", "frequency", "duration"):
            _require(_number(settings[key]) and settings[key] > 0, f"{key} must be positive and finite")
        self._manifest = manifest
        doc = manifest.document
        self._joint = settings["joint"]
        self._names = tuple(doc["joints"]["canonical_order"] or ())
        _require(self._joint in self._names, "unknown canonical joint")
        self._amplitude = settings["amplitude"]
        self.duration_s = settings["duration"]
        self._omega = math.tau * settings["frequency"]
        hz = (doc["io"]["rates"] or {}).get("command_hz")
        _require(_number(hz) and 2 * settings["frequency"] < hz and _number(self._omega * self.duration_s),
                 "frequency must be below half the command rate and phase must be finite")
        hold = calibration_gains(manifest)
        velocities = calibration_velocity_limits(manifest)
        self._settings = {}
        limits = doc["limits"]
        slew = limits.get("slew")
        for name in self._names:
            position = _position_limit(manifest, name, calibration=True)
            velocity = velocities[name]
            effort = _limit(limits["effort"], "effort", name)
            kp, kd = hold["kp"][name], hold["kd"][name]
            _within(0, effort, name, "feedforward")
            speed = self._omega * self._amplitude if name == self._joint else 0
            _within(speed, velocity, name, "peak velocity")
            _within(-speed, velocity, name, "peak velocity")
            # Also bound amplitude independently of frequency. A stationary
            # joint at the measured origin must tolerate either target peak.
            if name == self._joint:
                _within(kp * self._amplitude, effort, name, "amplitude PD effort")
                _within(-kp * self._amplitude, effort, name, "amplitude PD effort")
            if slew is not None:
                rate = slew.get(name)
                _require(_number(rate) and rate > 0, f"limits.slew.{name}: expected a positive rate")
                _require(speed <= rate, f"limits.slew.{name}: peak velocity too high")
            self._settings[name] = position, velocity, effort, kp, kd
        self._guard = None
        self.requested_at = None
        self.elapsed = 0.
        self._sequence = 0

    def check_origin(self, positions):
        """Check an observation without latching it as the control origin."""
        _require(isinstance(positions, dict) and positions.keys() == self._settings.keys(),
                 "expected all measured joint positions")
        issues = []
        for name in self._names:
            center = positions[name]
            _require(_number(center), f"{name}: invalid measured origin")
            span = self._amplitude if name == self._joint else 0
            bounds = self._settings[name][0]
            low, high = center - span, center + span
            _require(_number(low) and _number(high), f"{name}: non-finite sine range")
            if bounds is not None and not bounds.low <= low <= high <= bounds.high:
                actual = f"sine range [{low:.8g}, {high:.8g}]" if span else f"hold position {center:.8g}"
                issues.append(f"{name}: {actual} rad outside [{bounds.low}, {bounds.high}] rad")
        _require(not issues, ". ".join(issues))

    def tick(self, guard: Supervisor, state: RobotState) -> CommandFrame | None:
        if (guard.manifest is not self._manifest or guard.phase not in ("armed", "active")
                or self._guard is not None and self._guard is not guard):
            raise AuthorityError("calibration requires its own armed session")
        now = guard.clock()
        _require(_number(now) and (self.requested_at is None or now >= self.requested_at), "invalid sender clock")
        _require(state.target_id == guard.target and state.qpos is None and state.qvel is None
                 and any(i.name == "joint_state" and i.valid is True for i in state.inputs)
                 and tuple(j.name for j in state.joints) == self._names,
                 "expected measured device joints in canonical order")
        if self._guard is None:
            _require(guard.phase == "armed", "must start before the first command")
            self._origin = {sample.name: sample.position for sample in state.joints}
            self.check_origin(self._origin)
            self._guard = guard
        self.requested_at = now
        self.elapsed = 0. if guard.first_control_at is None else now - guard.first_control_at
        if self.elapsed >= self.duration_s:
            return None
        offset = self._amplitude * math.sin(self._omega * self.elapsed)
        targets = []
        for sample in state.joints:
            name = sample.name
            position, velocity, effort, kp, kd = self._settings[name]
            _within(sample.position, position, name, "measured position")
            _within(sample.velocity, velocity, name, "measured velocity")
            _within(sample.effort, effort, name, "measured effort")
            q = self._origin[name] + (offset if name == self._joint else 0)
            predicted = kp * (q - sample.position) - kd * sample.velocity
            _within(predicted, effort, name, "PD effort")
            targets.append((name, PositionPd(q, 0., kp, kd, 0., effort.low, effort.high)))
        self._sequence += 1
        return CommandFrame(guard.target, guard.generation, guard.session, "omo", "calibration",
                            self._sequence, command_deadline(now, guard.ttl), mode=POSITION_PD, targets=tuple(targets))
