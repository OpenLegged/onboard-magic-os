"""The typed robot state and command frame: the one contract between the
control host, the protection path and every adapter.

The host builds a :class:`CommandFrame` from a controller's output, a
transport carries it, and the adapter runs :func:`check_frame` at its single
actuator entry before anything reaches a motor. Normal and stop frames go
through the same function, so a stop is not a second, unchecked path.

Plain data and plain Python — no ROS, no MuJoCo, no numpy. A transport
encodes it however it wants; whatever it decodes is checked here again.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass

CONTROL = "control"
STOP = "stop"
EFFORT = "effort"
POSITION_PD = "position_pd"
MODES = (EFFORT, POSITION_PD)
# A simulation capability. Never include it in the hardware mode set.
MUJOCO_CTRL = "mujoco_ctrl"
SUBSTEP_PD = "substep_pd"
PROJECT_MODES = (MUJOCO_CTRL, SUBSTEP_PD)
PROTOCOL = 2

# What the adapter is doing with the session's command. Every state carries
# it, so a host on the other side of a transport learns when the adapter
# ended a command itself.
IDLE = "idle"
ACTIVE = "active"
STOPPED = "stopped"
FAULT = "fault"


@dataclass(frozen=True)
class Range:
    """A closed interval of allowed values."""

    low: float
    high: float


@dataclass(frozen=True)
class JointLimits:
    """What an adapter allows for one joint. ``None`` means the adapter
    declares no limit of that kind — not that anything goes: a frame is
    still checked against every limit that is declared."""

    position: Range | None = None
    velocity: Range | None = None
    effort: Range | None = None
    kp: Range | None = None
    kd: Range | None = None


@dataclass(frozen=True)
class Actuation:
    """Where the model keeps one commanded joint."""

    actuator: int
    qpos: int
    dof: int


@dataclass(frozen=True)
class AdapterInfo:
    """What an adapter is, as it tells the other side of a transport: who it
    is and which joints it commands, in order, with where each lives in the
    model. Sent once, and again after every reset."""

    target_id: str
    joints: tuple[str, ...]
    actuation: Mapping[str, Actuation]
    protocol: int = 1  # v1 is readable for old recordings, never for active control
    control_period: float | None = None
    timestep: float | None = None
    modes: tuple[str, ...] = ()
    limits: Mapping[str, JointLimits] | None = None


@dataclass(frozen=True)
class JointSample:
    """One joint as the adapter read it. ``effort`` is the torque the
    adapter's last actuator update applied."""

    name: str
    position: float
    velocity: float
    effort: float


@dataclass(frozen=True)
class ImuSample:
    """Orientation as (w, x, y, z), angular velocity and linear acceleration
    in the body frame."""

    orientation: tuple[float, float, float, float]
    angular_velocity: tuple[float, float, float]
    linear_acceleration: tuple[float, float, float]


@dataclass(frozen=True)
class InputStatus:
    """Whether a required input was valid when the state was sampled."""

    name: str
    valid: bool


# Simulation state arrays, flattened in the simulator's native order.
# The pair is (model dimension, elements per row). Geometry and other
# potentially large arrays are requested only by projects that read them.
SIM_DATA_CORE = {
    "ctrl": ("nu", 1),
    "sensordata": ("nsensordata", 1),
    "xquat": ("nbody", 4),
    "xpos": ("nbody", 3),
    "qfrc_actuator": ("nv", 1),
    "actuator_force": ("nu", 1),
    "cvel": ("nbody", 6),
}
SIM_DATA_SHAPES = {
    **SIM_DATA_CORE,
    "xmat": ("nbody", 9),
    "body_linvel_world": ("nbody", 3),
    "body_linvel_local": ("nbody", 3),
    "body_angvel_world": ("nbody", 3),
    "body_angvel_local": ("nbody", 3),
    "geom_xpos": ("ngeom", 3),
    "geom_xmat": ("ngeom", 9),
    "site_xpos": ("nsite", 3),
    "site_xmat": ("nsite", 9),
    "flexvert_xpos": ("nflexvert", 3),
    "actuator_length": ("nu", 1),
    "actuator_velocity": ("nu", 1),
    "qfrc_applied": ("nv", 1),
    "qfrc_bias": ("nv", 1),
    "qfrc_passive": ("nv", 1),
    "qfrc_constraint": ("nv", 1),
}


@dataclass(frozen=True)
class RobotState:
    """The robot as the adapter sees it. ``generation`` changes on every
    reset, ``sequence`` counts the adapter's control periods and ``stamp``
    is the adapter clock — the clock a command's expiry is read against.
    ``status`` and ``reason`` say what the adapter is doing with the
    session's command, so a host that is not in the adapter's process still
    hears when the adapter ended it."""

    target_id: str
    generation: int
    sequence: int
    stamp: float
    status: str
    joints: tuple[JointSample, ...]
    inputs: tuple[InputStatus, ...]
    imu: ImuSample | None = None
    reason: str | None = None
    # An optional complete generalized state, including free and passive joints.
    # Hardware sources may instead report measured joints and IMU only.
    qpos: tuple[float, ...] | None = None
    qvel: tuple[float, ...] | None = None
    session: str | None = None
    # Dynamic buffers sampled by the simulator at the same control boundary.
    sim_data: Mapping[str, tuple[float, ...]] | None = None
    # Optional browser input snapshot for this simulation step only.
    controls: tuple[dict, ...] | None = None
    parameters: Mapping[str, float] | None = None
    # Browser observation slots, by compiled node id, as little-endian float32.
    sensors: Mapping[str, tuple[bytes, ...]] | None = None


@dataclass(frozen=True)
class PositionPd:
    """A position PD target. The adapter evaluates
    ``tau = kp * (q_des - q) + kd * (dq_des - dq) + tau_ff`` and holds the
    result to the controller's own ``[tau_min, tau_max]``; the adapter's
    effort limit may only narrow that interval."""

    q_des: float
    dq_des: float
    kp: float
    kd: float
    tau_ff: float
    tau_min: float
    tau_max: float


@dataclass(frozen=True)
class Effort:
    """A direct torque target."""

    tau: float


@dataclass(frozen=True)
class MujocoCtrl:
    """One raw data.ctrl value. Its units and limits belong to the MJCF actuator."""

    ctrl: float


@dataclass(frozen=True)
class SubstepPd:
    """One slot of BotLab's project-declared substep PD buffers."""

    target: float
    kp: float
    kd: float
    effort_min: float
    effort_max: float


Target = PositionPd | Effort | MujocoCtrl | SubstepPd
TARGET_TYPES = {
    EFFORT: Effort, POSITION_PD: PositionPd, MUJOCO_CTRL: MujocoCtrl, SUBSTEP_PD: SubstepPd,
}
WIRE_MODES = tuple(TARGET_TYPES)


@dataclass(frozen=True)
class CommandFrame:
    """One command to one robot.

    A control frame carries a target per authorized joint in one mode. A
    stop frame carries nothing else: it ends the session's command and is
    accepted whatever its sequence or expiry. ``expires_at`` is read on the
    adapter clock and a frame is executed at actuator updates strictly
    before it; resending the same sequence does not extend it.
    """

    target_id: str
    generation: int
    session: str
    controller: str
    task: str
    sequence: int
    expires_at: float
    kind: str = CONTROL
    mode: str = POSITION_PD
    targets: tuple[tuple[str, Target], ...] = ()


@dataclass(frozen=True)
class Gate:
    """What the adapter is when a frame arrives: who it is, which session
    holds control (``None`` until a control frame binds one), the last
    control sequence it applied, and what it can execute."""

    target_id: str
    generation: int
    modes: tuple[str, ...]
    joints: Mapping[str, JointLimits]
    session: str | None = None
    last_sequence: int = -1


@dataclass(frozen=True)
class Receipt:
    """What the adapter did with one frame, read on its own clock."""

    accepted: bool
    sequence: int | None
    reason: str | None
    stamp: float
    target_id: str | None = None
    generation: int | None = None
    session: str | None = None
    kind: str | None = None

    def answers(self, frame: CommandFrame) -> bool:
        """STOP can share the last control sequence. It cannot share its receipt."""
        return (self.target_id, self.generation, self.session, self.kind, self.sequence) == (
            frame.target_id, frame.generation, frame.session, frame.kind, frame.sequence,
        )


@dataclass(frozen=True)
class PeriodReport:
    """How one control period ended: its number on the adapter, the adapter
    clock, and what became of the command."""

    sequence: int
    stamp: float
    status: str
    reason: str | None


def torque(mode: str, target: Target, position: float, velocity: float) -> float:
    """The joint torque one validated target asks for at one actuator update.

    ``position_pd`` is evaluated here and nowhere else, so it runs exactly
    once per update on any adapter. Not finite means the state it was read
    from is not usable; the caller stops instead of writing it.
    """
    if mode == EFFORT:
        return float(target.tau)
    if mode != POSITION_PD:
        raise ValueError(f"{mode!r} does not specify a joint torque")
    tau = (
        target.kp * (target.q_des - position)
        + target.kd * (target.dq_des - velocity)
        + target.tau_ff
    )
    return min(max(tau, target.tau_min), target.tau_max)


def check_frame(frame: CommandFrame, gate: Gate, *, now: float | None) -> str | None:
    """The final output gate: ``None`` when the adapter may execute the
    frame, else the one reason it may not. Nothing is repaired or clipped
    here; a frame that fails is refused as a whole."""
    problem = _malformed(frame)
    if problem is not None:
        return problem
    if frame.target_id != gate.target_id:
        return (
            f"target mismatch: the frame is for {frame.target_id!r}, "
            f"this adapter is {gate.target_id!r}"
        )
    if frame.generation != gate.generation:
        return (
            f"stale generation: the frame is from generation {frame.generation}, "
            f"the adapter is on {gate.generation}"
        )
    if gate.session is not None and frame.session != gate.session:
        return (
            f"session mismatch: the frame is from session {frame.session!r}, "
            f"control is held by {gate.session!r}"
        )
    if frame.kind == STOP:
        return None
    if frame.sequence <= gate.last_sequence:
        return (
            f"old sequence {frame.sequence}: the last applied is {gate.last_sequence}; "
            "a resend does not extend a command"
        )
    # Only the browser simulator has no actuator deadline. A delayed
    # update still changes the simulated trajectory. All other checks apply.
    if now is None:
        if gate.target_id != "sim" or set(gate.modes) != set(PROJECT_MODES):
            return "missing adapter clock"
    elif now >= frame.expires_at:
        return (
            f"expired at {frame.expires_at:g} s; the adapter clock reads {now:g} s"
        )
    if frame.mode not in gate.modes:
        return (
            f"mode {frame.mode!r} is not supported; this adapter takes "
            + ", ".join(gate.modes)
        )
    return _check_targets(frame, gate)


def _check_targets(frame: CommandFrame, gate: Gate) -> str | None:
    seen = set()
    for name, target in frame.targets:
        if name in seen:
            return f"joint {name!r}: named twice in one frame"
        seen.add(name)
        limits = gate.joints.get(name)
        if limits is None:
            return (
                f"joint {name!r}: not authorized; authorized joints are "
                + ", ".join(gate.joints)
            )
        problem = _check_target(name, target, limits)
        if problem is not None:
            return problem
    missing = [name for name in gate.joints if name not in seen]
    if missing:
        return (
            f"frame names {len(seen)} of {len(gate.joints)} joints; missing: "
            + ", ".join(missing)
        )
    return None


def _check_target(name: str, target: Target, limits: JointLimits) -> str | None:
    where = f"joint {name!r}"
    if isinstance(target, MujocoCtrl):
        # The gate checked that ctrl is finite. MuJoCo applies ctrlrange and
        # forcerange at different stages, neither is the joint position range.
        return None
    if isinstance(target, SubstepPd):
        if target.effort_min > target.effort_max:
            return f"{where}: effort_min exceeds effort_max"
        return None
    if isinstance(target, Effort):
        return _outside(where, "tau", target.tau, limits.effort)
    for field, limit in (
        ("q_des", limits.position),
        ("dq_des", limits.velocity),
        ("kp", limits.kp),
        ("kd", limits.kd),
    ):
        problem = _outside(where, field, getattr(target, field), limit)
        if problem is not None:
            return problem
    if target.kp < 0 or target.kd < 0:
        return f"{where}: kp and kd must not be negative"
    if target.tau_min > target.tau_max:
        return f"{where}: tau_min {target.tau_min:g} is above tau_max {target.tau_max:g}"
    if limits.effort is not None and (
        target.tau_min < limits.effort.low or target.tau_max > limits.effort.high
    ):
        return (
            f"{where}: the torque range [{target.tau_min:g}, {target.tau_max:g}] "
            f"is wider than the effort range {_span(limits.effort)}"
        )
    return None


def _outside(where: str, field: str, value, limit: Range | None) -> str | None:
    if limit is not None and not limit.low <= value <= limit.high:
        return f"{where}: {field} {value:g} is outside {_span(limit)}"
    return None


def _span(limit: Range) -> str:
    return f"[{limit.low:g}, {limit.high:g}]"


def _malformed(frame: CommandFrame) -> str | None:
    if not isinstance(frame, CommandFrame):
        return "frame: not a CommandFrame"
    for name in ("target_id", "session", "controller", "task"):
        if not _text(getattr(frame, name)):
            return f"frame.{name}: must be a non-empty string"
    for name in ("generation", "sequence"):
        if not _count(getattr(frame, name)):
            return f"frame.{name}: must be a non-negative integer"
    if not (_number(frame.expires_at) or (
        frame.kind == STOP and isinstance(frame.expires_at, float) and frame.expires_at == math.inf
    )):
        return "frame.expires_at: must be a number of seconds"
    if frame.kind not in (CONTROL, STOP):
        return f"frame.kind: {frame.kind!r} is not one of {CONTROL}, {STOP}"
    if frame.kind == STOP:
        if frame.mode != "" or frame.targets != ():
            return "frame: a stop frame carries no mode and no targets"
        return None
    if frame.mode not in WIRE_MODES:
        return f"frame.mode: {frame.mode!r} is not one of {', '.join(WIRE_MODES)}"
    if not isinstance(frame.targets, (tuple, list)) or not frame.targets:
        return "frame.targets: must be a non-empty list of (joint name, target)"
    for item in frame.targets:
        if (
            not isinstance(item, (tuple, list))
            or len(item) != 2
            or not _text(item[0])
        ):
            return "frame.targets: each entry is a (joint name, target) pair"
        problem = _malformed_target(frame.mode, item[0], item[1])
        if problem is not None:
            return problem
    return None


def _malformed_target(mode: str, name: str, target) -> str | None:
    expected = TARGET_TYPES[mode]
    if not isinstance(target, expected):
        return f"joint {name!r}: {mode} frames carry {expected.__name__} targets"
    for field in expected.__dataclass_fields__:
        if not _number(getattr(target, field)):
            return f"joint {name!r}: {field} must be a finite number"


def _text(value) -> bool:
    return isinstance(value, str) and value != ""


def _count(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _number(value) -> bool:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:  # an integer too large for a float is not a finite one
        return False
