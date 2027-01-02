"""The typed robot state and command frame: the one contract between the
control host, the protection path and every adapter.

The host builds a :class:`CommandFrame` from a controller's output, a
transport carries it, and the adapter runs :func:`check_frame` at its single
actuator entry before anything reaches a motor. Normal and stop frames go
through the same function, so a stop is not a second, unchecked path.

Plain data and plain Python — no ROS, no MuJoCo. The one thing over NumPy is
:class:`FloatVector`, a column of floats the page's wire hands over without
boxing a float. A transport encodes it however it wants; whatever it decodes is
checked here again.
"""

from __future__ import annotations

import math
import operator
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Union

import numpy as np

CONTROL = "control"
STOP = "stop"
EFFORT = "effort"
POSITION_PD = "position_pd"
MODES = (EFFORT, POSITION_PD)
# A simulation capability. Never include it in the hardware mode set.
MUJOCO_CTRL = "mujoco_ctrl"
BOTLAB = "botlab"
WEB_PROTOCOL = 3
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

    def intersect(self, other: JointLimits) -> JointLimits:
        """Compile both sets of bounds once. Disjoint intervals admit no value."""
        def shared(a, b):
            if a is None or b is None:
                return b if a is None else a
            return Range(max(a.low, b.low), min(a.high, b.high))

        return JointLimits(
            shared(self.position, other.position), shared(self.velocity, other.velocity),
            shared(self.effort, other.effort), shared(self.kp, other.kp), shared(self.kd, other.kd),
        )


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
    dimensions: Mapping[str, int] | None = None
    # BotLab wire negotiation (protocol minor 1): optional clock declaration.
    wire: str | None = None
    protocol_minor: int | None = None
    clock_modes: tuple[str, ...] | None = None
    default_clock_mode: str | None = None
    max_step_substeps: int | None = None

    @classmethod
    def browser(cls, *, nq, nv, nu, control_period, timestep, wire=None,
                protocol_minor=None, clock_modes=None, default_clock_mode=None,
                max_step_substeps=None):
        """The scene advertises array widths, without a joint or drive table."""
        return cls("sim", (), {}, WEB_PROTOCOL, control_period, timestep, (BOTLAB,),
                   dimensions={"nq": nq, "nv": nv, "nu": nu},
                   wire=wire, protocol_minor=protocol_minor,
                   clock_modes=None if clock_modes is None else tuple(clock_modes),
                   default_clock_mode=default_clock_mode,
                   max_step_substeps=max_step_substeps)

    @property
    def web_hil(self) -> bool:
        return (self.protocol == WEB_PROTOCOL and self.target_id == "sim"
                and self.modes == (BOTLAB,) and self.dimensions is not None)

    @property
    def offers_realtime(self) -> bool:
        """Whether the page asked for realtime on BotLab's wire. Everything else
        stays on the lockstep contract, byte for byte."""
        return (self.web_hil and self.wire == "omob/1"
                and self.default_clock_mode == "realtime"
                and self.clock_modes is not None
                and "realtime" in self.clock_modes
                and self.protocol_minor is not None and self.protocol_minor >= 1)

    def matches_step(self, before: RobotState, after: RobotState, frame: CommandFrame | None) -> bool:
        """One browser control advances one period, from any initial simulation time."""
        return (
            frame is not None and frame.kind == CONTROL
            and after.session == frame.session and after.status == ACTIVE and not after.paused
            and after.sequence == frame.sequence == before.sequence + 1
            and self.control_period is not None
            and math.isclose(after.stamp - before.stamp, self.control_period, rel_tol=1e-6)
        )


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


# A valid browser sample has only this one immutable input descriptor.
SIMULATION_INPUTS = (InputStatus("simulation", True),)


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


class FloatVector:
    """One column of floats as the page's wire read it: a detached, read-only
    NumPy array that equals the tuple of the floats in it.

    The wire used to box every qpos, qvel and sim_data value into a Python
    float, for the observation program to unbox them into its float64 buffers
    at once. Given to NumPy, this is the column itself — ``np.copyto`` and
    ``place[:] = column`` copy it in C, with no float boxed; read as a
    sequence, it is the tuple it equals, and that is what it pickles as.
    """

    __slots__ = ("_array", "_tuple")

    def __init__(self, array) -> None:
        self._array = array
        self._tuple = None  # the column as a tuple, made the first time it is read as one

    def _as_tuple(self) -> tuple:
        if self._tuple is None:
            self._tuple = tuple(self._array.tolist())
        return self._tuple

    def __array__(self, dtype=None, copy=None):
        array = np.asarray(self._array, dtype=dtype) if dtype is not None else self._array
        return np.array(array, copy=True) if copy else array

    def __len__(self) -> int:
        return len(self._array)

    def __getitem__(self, index):
        if isinstance(index, slice):
            return tuple(self._array[index].tolist())
        return float(self._array[operator.index(index)])

    def __iter__(self):
        return iter(self._as_tuple())

    def __eq__(self, other):
        if type(other) is FloatVector:
            return self._array.shape == other._array.shape and bool(np.array_equal(self._array, other._array))
        if isinstance(other, tuple):
            return len(other) == len(self._array) and self._as_tuple() == other
        if isinstance(other, np.ndarray):
            return bool(np.array_equal(self._array, other))
        return NotImplemented

    def __hash__(self) -> int:
        return hash(self._as_tuple())

    def __repr__(self) -> str:
        return repr(self._as_tuple())

    def __reduce__(self):
        # A plain pickle reads this back as a builtin tuple. The page link's own reader
        # admits no global at all, so a RobotState never lets one get that far (``__getstate__``).
        return tuple, (self._as_tuple(),)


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
    # A browser heartbeat holding the pending control at the last physics boundary.
    paused: bool = False
    # Hardware vectors mapped by sensor name, independent of browser observation slots.
    measurements: dict[str, tuple[float, ...]] | None = None
    # Realtime only: the sequence of the command in effect when this state was sampled.
    last_applied_command_seq: int | None = None

    def __getstate__(self):
        """As pickle writes a state: every column as the plain tuple it equals. The page
        link's state is handed between processes through an unpickler that admits this
        module's classes and nothing else, and a reducer's callable is a global."""
        state = self.__dict__.copy()
        for name in ("qpos", "qvel"):
            if type(state[name]) is FloatVector:
                state[name] = state[name]._as_tuple()
        fields = state["sim_data"]
        if fields is not None and any(type(values) is FloatVector for values in fields.values()):
            state["sim_data"] = {name: values._as_tuple() if type(values) is FloatVector else values
                                 for name, values in fields.items()}
        return state


@dataclass(frozen=True)
class PositionPd:
    """Position and velocity targets, gains and controller-supplied feedforward.

    The simulator limits the total PD plus feedforward torque to
    ``[tau_min, tau_max]`` and any narrower motor limits. The ROS mappings
    select which targets and gains to send. A mapped effort field carries
    zero or ``tau_ff`` as configured.
    """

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


Target = Union[PositionPd, Effort, MujocoCtrl]
TARGET_TYPES = {
    EFFORT: Effort, POSITION_PD: PositionPd, MUJOCO_CTRL: MujocoCtrl,
}
WIRE_MODES = (*TARGET_TYPES, BOTLAB)


@dataclass(frozen=True)
class CommandFrame:
    """One command to one robot.

    A browser control carries the BotLab output. A joint command carries
    a target per authorized joint in one mode. A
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
    output: dict | None = None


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
    dimensions: Mapping[str, int] | None = None
    # Physical drivers receive feedforward directly, without the simulation clamp.
    feedforward_joints: frozenset[str] = frozenset()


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

    The simulator evaluates PD once per physics step. Hardware message
    conventions are handled separately by the device encoder.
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
    if now is None:
        return "missing adapter clock"
    if now >= frame.expires_at:
        return (
            f"expired at {frame.expires_at:g} s; the adapter clock reads {now:g} s"
        )
    if frame.mode not in gate.modes:
        return (
            f"mode {frame.mode!r} is not supported; this adapter takes "
            + ", ".join(gate.modes)
        )
    if frame.mode == BOTLAB:
        if gate.target_id != "sim" or gate.modes != (BOTLAB,) or gate.dimensions is None:
            return "BotLab output requires a browser simulation"
        return check_output(frame.output, gate.dimensions)
    return _check_targets(frame, gate)


_OUTPUT_KEYS = {"ctrl", "substepPd"}
_PD_COLUMNS = ("target", "kps", "kds", "effortMin", "effortMax")
_PD_INDICES = {"ctrlIndices": "nu", "qposIndices": "nq", "qvelIndices": "nv"}
_PD_KEYS = {*_PD_COLUMNS, *_PD_INDICES}
_PD_KEY_SETS = (_PD_KEYS, _PD_KEYS | {"tauFf"})
_NUMERIC_TYPES = {int, float}
_INDEX_TYPES = {int}


def _plain_column(values, types):
    # For short columns the scalar checks cost less than a separate type pass.
    # Check exact types before using builtins that would also accept bool.
    if len(values) < 8 or type(values) is not list:
        return False
    try:
        return set(map(type, values)) <= types
    except TypeError:  # A numeric subclass may have an unhashable metaclass.
        return False


def _finite_column(values):
    return _python_finite_column(values)


def _python_finite_column(values):
    if _plain_column(values, _NUMERIC_TYPES):
        try:
            return all(map(math.isfinite, values))
        except OverflowError:
            return False  # An integer outside the finite float range.
    return all(map(_number, values))


def _float_column(values) -> tuple[float, ...] | None:
    """Validate and unpack one state vector in the simulator's original order."""
    if not isinstance(values, list):
        return None
    return tuple(map(float, values)) if _python_finite_column(values) else None


def _valid_indices(values, length):
    if _plain_column(values, _INDEX_TYPES):
        return min(values) >= 0 and max(values) < length
    for i in values:
        if not _count(i) or i >= length:
            return False
    return True


def check_output(output, dimensions) -> str | None:
    """Validate a complete BotLab step before handing its buffers to physics."""
    if not isinstance(output, dict) or not output or not output.keys() <= _OUTPUT_KEYS:
        return "expected BotLab ctrl and/or substepPd"
    nu = dimensions["nu"]
    if "ctrl" in output:
        ctrl = output["ctrl"]
        if not isinstance(ctrl, list) or len(ctrl) != nu or not _finite_column(ctrl):
            return f"expected finite ctrl[{nu}]"
    if "substepPd" not in output:
        return None
    pd = output["substepPd"]
    if not isinstance(pd, dict) or pd.keys() not in _PD_KEY_SETS:
        return "incomplete substepPd buffers"
    if (not all(isinstance(v, list) for v in pd.values())
            or not pd["target"] or len(set(map(len, pd.values()))) != 1):
        return "incomplete substepPd buffers"
    for key in pd.keys() - _PD_INDICES.keys():
        if not _finite_column(pd[key]):
            return "non-finite substepPd value"
    if any(map(operator.gt, pd["effortMin"], pd["effortMax"])):
        return "substepPd effortMin exceeds effortMax"
    for name, dimension in _PD_INDICES.items():
        if not _valid_indices(pd[name], dimensions[dimension]):
            return f"invalid substepPd.{name} index"
    if len(set(pd["ctrlIndices"])) != len(pd["ctrlIndices"]):
        return "duplicate substepPd actuator"
    return None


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
        if (name in gate.feedforward_joints and isinstance(target, PositionPd)
                and not target.tau_min <= target.tau_ff <= target.tau_max):
            return f"joint {name!r}: tau_ff {target.tau_ff:g} is outside [{target.tau_min:g}, {target.tau_max:g}]"
    # Every seen name is unique and authorized. Only a short frame needs a scan.
    if len(seen) != len(gate.joints):
        missing = [name for name in gate.joints if name not in seen]
        return (
            f"frame names {len(seen)} of {len(gate.joints)} joints; missing: "
            + ", ".join(missing)
        )
    return None


def _check_target(name: str, target: Target, limits: JointLimits) -> str | None:
    if isinstance(target, MujocoCtrl):
        # The gate checked that ctrl is finite. MuJoCo applies ctrlrange and
        # forcerange at different stages, neither is the joint position range.
        return None
    if isinstance(target, Effort):
        return _outside(name, "tau", target.tau, limits.effort)
    # This check runs for every joint in a new command. Avoid constructing
    # field tables and formatting diagnostic strings on the success path.
    problem = (_outside(name, "q_des", target.q_des, limits.position)
               or _outside(name, "dq_des", target.dq_des, limits.velocity)
               or _outside(name, "kp", target.kp, limits.kp)
               or _outside(name, "kd", target.kd, limits.kd))
    if problem:
        return problem
    if target.kp < 0 or target.kd < 0:
        return f"joint {name!r}: kp and kd must not be negative"
    if target.tau_min > target.tau_max:
        return f"joint {name!r}: tau_min {target.tau_min:g} is above tau_max {target.tau_max:g}"
    if limits.effort is not None and (
        target.tau_min < limits.effort.low or target.tau_max > limits.effort.high
    ):
        return (
            f"joint {name!r}: the torque range [{target.tau_min:g}, {target.tau_max:g}] "
            f"is wider than the effort range {_span(limits.effort)}"
        )
    return None


def _outside(name: str, field: str, value, limit: Range | None) -> str | None:
    if limit is not None and not limit.low <= value <= limit.high:
        return f"joint {name!r}: {field} {value:g} is outside {_span(limit)}"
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
        if frame.mode != "" or frame.targets != () or frame.output is not None:
            return "frame: a stop frame carries no mode and no targets"
        return None
    if frame.mode not in WIRE_MODES:
        return f"frame.mode: {frame.mode!r} is not one of {', '.join(WIRE_MODES)}"
    if frame.mode == BOTLAB:
        return None if frame.targets == () else "BotLab outputs cannot carry joint targets"
    if frame.output is not None:
        return "joint commands cannot carry BotLab outputs"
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
    if type(target) is PositionPd and all(map(_number, (
        target.q_des, target.dq_des, target.kp, target.kd, target.tau_ff, target.tau_min, target.tau_max,
    ))):
        return None
    for field in expected.__dataclass_fields__:
        if not _number(getattr(target, field)):
            return f"joint {name!r}: {field} must be a finite number"


def _text(value) -> bool:
    return isinstance(value, str) and value != ""


def _count(value) -> bool:
    if type(value) is int:
        return value >= 0
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _number(value) -> bool:
    if type(value) is float:
        return math.isfinite(value)
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:  # an integer too large for a float is not a finite one
        return False
