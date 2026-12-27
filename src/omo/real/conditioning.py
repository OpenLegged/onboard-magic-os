"""Per-policy-frame conditioning and command-rate limits on measured samples."""

from __future__ import annotations

import math
from dataclasses import replace

from .._errors import AdapterError
from ..contract import (
    CONTROL,
    EFFORT,
    POSITION_PD,
    CommandFrame,
    Effort,
    RobotState,
    _malformed,
    _number,
)
from ..gravity_guard import GravityGuard, quaternion_gravity, validate_gravity_guard
from ..torque_speed import TorqueSpeed, parse_torque_speed


def _require(condition, message):
    if not condition:
        raise AdapterError(f"conditioning.{message}")


def _fields(value, names, path):
    _require(isinstance(value, dict) and value.keys() == names,
             f"{path}: expected exactly {', '.join(sorted(names))}")


def _positive(value, path):
    _require(_number(value) and value > 0, f"{path}: expected a positive finite number")
    return float(value)


def _transition_frames(document, transition):
    duration = _positive(transition["duration_s"], "transition.duration_s")
    io = document.get("io")
    rates = io.get("rates") if isinstance(io, dict) else None
    _require(isinstance(rates, dict), "transition requires io.rates.control_hz")
    hz = _positive(rates.get("control_hz"), "transition requires io.rates.control_hz")
    return _positive(duration * hz, "transition frame count")


def validate_conditioning(document, path=None) -> dict[str, TorqueSpeed] | None:
    """Validate declarations and compile curves. Reading project assets is deferred."""
    if "conditioning" not in document:
        return
    spec = document["conditioning"]
    sections = {"torque_speed", "gravity_guard", "transition", "position_policy"}
    _require(isinstance(spec, dict) and spec and spec.keys() <= sections,
             "configuration: expected torque_speed, gravity_guard, transition or position_policy")
    policy = spec.get("position_policy", "reject")
    _require(policy in ("reject", "clamp"), "position_policy: expected reject or clamp")
    if "transition" in spec or policy == "clamp":
        layout = document.get("joints")
        order = layout.get("canonical_order") if isinstance(layout, dict) else None
        _require(isinstance(order, list) and order and all(isinstance(n, str) and n for n in order)
                 and len(set(order)) == len(order), "configuration requires joints.canonical_order")
        joints = set(order)
    if policy == "clamp":
        limits = document.get("limits")
        positions = limits.get("position") if isinstance(limits, dict) else None
        _fields(positions, joints, "position_policy requires limits.position")
        for name, pair in positions.items():
            if pair is None:
                continue  # An explicitly continuous joint has no mechanical stop.
            _require(isinstance(pair, list) and len(pair) == 2 and all(map(_number, pair))
                     and pair[0] <= pair[1],
                     f"position_policy requires finite ordered limits.position.{name}")
    if "transition" in spec:
        transition = spec["transition"]
        _fields(transition, {"duration_s", "from", "nominal_positions"}, "transition")
        _require(transition["from"] == "measured", "transition.from: expected measured")
        _transition_frames(document, transition)
        nominal = transition["nominal_positions"]
        _fields(nominal, joints, "transition.nominal_positions")
        for name, angle in nominal.items():
            _require(_number(angle), f"transition.nominal_positions.{name}: expected a finite angle")
    if "gravity_guard" in spec:
        try:
            validate_gravity_guard(spec["gravity_guard"])
        except AdapterError as exc:
            raise AdapterError(f"conditioning.{exc}") from exc
    return parse_torque_speed(document)


def _position_bounds(name, target, sample, curve: TorqueSpeed, *, feedforward: bool):
    """Invert the PD equation at the two speed-dependent effort bounds."""
    try:
        low, high = curve.bounds(sample.velocity, target.tau_min, target.tau_max)
    except AdapterError as exc:
        raise AdapterError(f"conditioning.torque_speed.{name}: {exc}") from exc
    offset = target.kd * (float(target.dq_des) - sample.velocity)
    if feedforward:
        offset += target.tau_ff
    minimum = sample.position + (low - offset) / target.kp
    maximum = sample.position + (high - offset) / target.kp
    _require(_number(minimum) and _number(maximum), f"torque_speed.{name}: non-finite bounds")
    return minimum, maximum


def limit_drive_effort(manifest, frame, state):
    """Match the simulator's motor curve when the port takes torque directly.

    PD references belong to the controller. They are held unchanged between
    policy frames, including when a velocity sample changes.
    """
    if frame.mode != EFFORT or manifest.control is None or not manifest.control.torque_speed:
        return frame
    curves = manifest.control.torque_speed
    speeds = {joint.name: joint.velocity for joint in state.joints}
    if curves.keys() != speeds.keys() or dict(frame.targets).keys() != curves.keys():
        raise AdapterError("torqueSpeed requires exactly the configured joints")
    return replace(frame, targets=tuple(
        (name, Effort(curves[name].clip(target.tau, speeds[name]))) for name, target in frame.targets
    ))


class Conditioner:
    """Create once per replay. Call in policy order between the two static frame checks."""

    def __init__(self, manifest):
        doc = manifest.document
        self._curves = validate_conditioning(doc, manifest.path)
        self._feedforward = manifest.feedforward_joints
        spec = doc.get("conditioning", {})
        self._positions = doc["limits"]["position"] if spec.get("position_policy") == "clamp" else None
        self._transition = spec.get("transition")
        self._guard = GravityGuard(manifest.path, spec["gravity_guard"]) if "gravity_guard" in spec else None
        self._index = 0
        self._initial = None
        if self._transition:
            self._frames = _transition_frames(doc, self._transition)

    def apply(self, frame: CommandFrame, state: RobotState) -> CommandFrame:
        """Apply the transition and limits once for a new policy observation."""
        return self._condition(frame, state, advance=True)

    def limit(self, frame: CommandFrame, state: RobotState) -> CommandFrame:
        """Recheck a held target at the latest state without advancing policy history."""
        return self._condition(frame, state, advance=False)

    def _condition(self, frame, state, *, advance):
        if not (self._guard or self._curves or self._transition or self._positions):
            return frame
        problem = _malformed(frame)
        if problem:
            raise AdapterError(problem)
        _require(frame.kind == CONTROL, "configuration requires a control frame")
        _require(all(item.valid is True for item in state.inputs), "invalid measured input")
        if self._guard:
            gravity = quaternion_gravity(getattr(state.imu, "orientation", None))
            deviations = self._guard.check(gravity, advance=advance)
        if self._curves or self._transition or self._positions:
            frame = self._shape(frame, state, advance=advance)
        if advance:
            if self._guard:
                self._guard.commit(deviations)
            self._index += 1
        return frame

    def _shape(self, frame, state, *, advance):
        if self._transition or self._positions:
            _require(frame.mode == POSITION_PD, "PD conditioning requires position_pd")
        _require(isinstance(state.joints, (tuple, list))
                 and all(isinstance(getattr(item, "name", None), str) for item in state.joints),
                 "PD conditioning requires named joint samples")
        samples = {sample.name: sample for sample in state.joints}
        expected = self._curves or self._positions or self._transition["nominal_positions"]
        _require(len(samples) == len(state.joints) and samples.keys() == expected.keys()
                 and len(frame.targets) == len(samples) and dict(frame.targets).keys() == samples.keys(),
                 "PD conditioning requires all canonical joints exactly once")
        initial = self._initial or samples
        targets = []
        for name, target in frame.targets:
            sample = samples[name]
            _require(all(map(_number, (sample.position, sample.velocity, sample.effort))),
                     f"{name}: non-finite joint sample")
            if frame.mode == EFFORT:
                targets.append((name, Effort(self._curves[name].clip(target.tau, sample.velocity))))
                continue
            _require(frame.mode == POSITION_PD, "PD conditioning requires position_pd")
            _require(target.kp > 0 and target.kd >= 0 and target.tau_min <= target.tau_max,
                     f"{name}: expected positive kp, nonnegative kd and ordered torque limits")
            desired = target.q_des
            if advance and self._transition and self._index + 1 < self._frames:
                # The project already blended the action. Replace only its starting anchor.
                nominal = self._transition["nominal_positions"][name]
                desired += (1 - (self._index + 1) / self._frames) * (float(initial[name].position) - nominal)
                _require(_number(desired), f"transition.{name}: non-finite position")
            lower, upper = -math.inf, math.inf
            if self._curves:
                lower, upper = _position_bounds(
                    name, target, sample, self._curves[name], feedforward=name in self._feedforward,
                )
            if self._positions and self._positions[name] is not None:
                low, high = self._positions[name]
                lower, upper = max(lower, low), min(upper, high)
                _require(lower <= upper, f"{name}: empty position and torque-speed intersection")
            targets.append((name, replace(target, q_des=min(max(desired, lower), upper))))
        if advance and self._transition:
            self._initial = initial
        return replace(frame, targets=tuple(targets))
