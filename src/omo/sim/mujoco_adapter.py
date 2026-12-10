"""MuJoCo simulation adapter: the single actuator entry of a simulated robot.

The adapter wraps an existing ``MjModel``/``MjData`` pair, so a controller
reading that state sees exactly what the adapter produced. It alone writes
``data.ctrl`` and advances physics. Every physics substep it evaluates the
active command once on the current state, writes the torque, then steps:
``position_pd`` is computed per substep, here and nowhere else. It never
edits joint state — a reset is a separate call, not a command.

The adapter clock is simulated time (``data.time``), so in a lockstep run a
command's expiry is exact. When no valid command is active every commanded
joint gets zero torque.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass

from .._errors import AdapterError
from ..contract import (
    MODES,
    STOP,
    CommandFrame,
    Gate,
    ImuSample,
    InputStatus,
    JointLimits,
    JointSample,
    Range,
    RobotState,
    Target,
    check_frame,
    torque,
)

IDLE = "idle"
ACTIVE = "active"
STOPPED = "stopped"
FAULT = "fault"


@dataclass(frozen=True)
class ImuSensors:
    """Named MuJoCo sensors the state's IMU sample is read from.
    ``orientation`` is a 4-component quaternion sensor, (w, x, y, z)."""

    gyro: str
    accelerometer: str
    orientation: str | None = None


@dataclass(frozen=True)
class Actuation:
    """Where the model keeps one commanded joint."""

    actuator: int
    qpos: int
    dof: int


@dataclass(frozen=True)
class Receipt:
    """What the adapter did with one frame, read on its own clock."""

    accepted: bool
    sequence: int | None
    reason: str | None
    stamp: float


@dataclass(frozen=True)
class PeriodReport:
    """One control period after ``decimation`` physics substeps."""

    sequence: int
    stamp: float
    status: str
    reason: str | None


class SimAdapter:
    def __init__(
        self,
        model,
        data,
        *,
        target_id: str = "sim",
        decimation: int = 1,
        imu: ImuSensors | None = None,
        mujoco=None,
    ):
        if mujoco is None:
            import mujoco as mujoco_module

            mujoco = mujoco_module
        if isinstance(decimation, bool) or not isinstance(decimation, int) or decimation < 1:
            raise AdapterError(f"decimation must be a positive integer, not {decimation!r}")
        self._mujoco = mujoco
        self.model = model
        self.data = data
        self.target_id = target_id
        self.decimation = decimation
        self.timestep = float(model.opt.timestep)
        read = _read_joints(mujoco, model)
        self.actuation: Mapping[str, Actuation] = {name: entry for name, (entry, _) in read.items()}
        self.limits: Mapping[str, JointLimits] = {name: limits for name, (_, limits) in read.items()}
        self._joint_of_actuator = {entry.actuator: name for name, entry in self.actuation.items()}
        self._imu = _read_imu(mujoco, model, imu)
        self._generation = 1
        self._session: str | None = None
        self._last_sequence = -1
        self._active: CommandFrame | None = None
        self._targets: dict[str, Target] = {}
        self._status = IDLE
        self._reason: str | None = None
        self._periods = 0

    # -- what the adapter is ------------------------------------------------

    @property
    def joints(self) -> tuple[str, ...]:
        """Commanded joints, in actuator order."""
        return tuple(self.actuation)

    @property
    def generation(self) -> int:
        return self._generation

    @property
    def session(self) -> str | None:
        """The session holding control; ``None`` until a control frame binds one."""
        return self._session

    @property
    def gate(self) -> Gate:
        return Gate(
            self.target_id, self._generation, MODES, self.limits,
            self._session, self._last_sequence,
        )

    @property
    def time(self) -> float:
        """The adapter clock: simulated seconds."""
        return float(self.data.time)

    @property
    def status(self) -> str:
        """``idle``, ``active``, ``stopped`` or ``fault``."""
        return self._status

    @property
    def reason(self) -> str | None:
        """Why the adapter stopped or faulted, when it did."""
        return self._reason

    def joint_of(self, actuator: int) -> str | None:
        """The commanded joint an actuator drives, or ``None``."""
        return self._joint_of_actuator.get(actuator)

    # -- state --------------------------------------------------------------

    def state(self) -> RobotState:
        data = self.data
        joints = tuple(
            JointSample(
                name,
                float(data.qpos[entry.qpos]),
                float(data.qvel[entry.dof]),
                float(data.ctrl[entry.actuator]),
            )
            for name, entry in self.actuation.items()
        )
        inputs = [
            InputStatus(
                "joint_state",
                all(_finite(item.position, item.velocity, item.effort) for item in joints),
            )
        ]
        sample = None
        if self._imu is not None:
            window = self._imu
            gyro = _read(data.sensordata, window["gyro"])
            acceleration = _read(data.sensordata, window["accelerometer"])
            orientation = (
                _read(data.sensordata, window["orientation"])
                if "orientation" in window
                else (1.0, 0.0, 0.0, 0.0)
            )
            sample = ImuSample(orientation, gyro, acceleration)
            inputs.append(InputStatus("imu", _finite(*orientation, *gyro, *acceleration)))
        return RobotState(
            self.target_id, self._generation, self._periods, self.time,
            joints, tuple(inputs), sample,
        )

    # -- commands -----------------------------------------------------------

    def command(self, frame: CommandFrame) -> Receipt:
        """Run the output gate. An accepted control frame becomes the active
        command; a refused one changes nothing, so the command already active
        simply runs until it expires."""
        now = self.time
        reason = check_frame(frame, self.gate, now=now)
        if reason is not None:
            known = isinstance(frame, CommandFrame) and isinstance(frame.sequence, int)
            return Receipt(False, frame.sequence if known else None, reason, now)
        if frame.kind == STOP:
            self._end(STOPPED, f"stop command {frame.sequence}")
            return Receipt(True, frame.sequence, None, now)
        self._session = frame.session
        self._last_sequence = frame.sequence
        self._active = frame
        self._targets = dict(frame.targets)
        self._status, self._reason = ACTIVE, None
        return Receipt(True, frame.sequence, None, now)

    def advance(self) -> PeriodReport:
        """Run one control period: ``decimation`` physics substeps."""
        for _ in range(self.decimation):
            self._substep()
        self._periods += 1
        if self._imu is not None:
            # Sensors describe the state before the last integration; refresh
            # them so the controller reads one consistent state.
            self._mujoco.mj_forward(self.model, self.data)
        return PeriodReport(self._periods, self.time, self._status, self._reason)

    def release(self) -> None:
        """Hand control back: the command ends and the session unbinds."""
        self._end(STOPPED, "control released")
        self._session = None
        self._last_sequence = -1

    def reset(self) -> int:
        """Start a new generation: control is released and the command
        forgotten. Restoring the physics state is the model owner's call."""
        self._generation += 1
        self._end(IDLE, None)
        self._session = None
        self._last_sequence = -1
        self._periods = 0
        return self._generation

    # -- internals ----------------------------------------------------------

    def _end(self, status: str, reason: str | None) -> None:
        """End the active command. The session keeps holding control until it
        is released or the adapter resets."""
        self._active = None
        self._targets = {}
        self._status, self._reason = status, reason

    def _substep(self) -> None:
        data = self.data
        active = self._active
        if active is not None and self.time >= active.expires_at:
            self._end(STOPPED, f"command {active.sequence} expired at {active.expires_at:g} s")
            active = None
        torques = {}
        for name, entry in self.actuation.items():
            if active is None:
                torques[entry.actuator] = 0.0
                continue
            value = torque(
                active.mode,
                self._targets[name],
                float(data.qpos[entry.qpos]),
                float(data.qvel[entry.dof]),
            )
            if not math.isfinite(value):
                self._end(FAULT, f"joint {name!r}: torque is not finite; motors are off")
                torques = {item.actuator: 0.0 for item in self.actuation.values()}
                break
            torques[entry.actuator] = value
        for actuator, value in torques.items():
            data.ctrl[actuator] = value
        self._mujoco.mj_step(self.model, data)


def _read_joints(mujoco, model) -> dict[str, tuple[Actuation, JointLimits]]:
    """Every joint a direct-torque actuator drives: where it lives in the
    model and which limits the compiled model declares for it."""
    scalar = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))
    read: dict[str, tuple[Actuation, JointLimits]] = {}
    for actuator in range(model.nu):
        if int(model.actuator_trntype[actuator]) != int(mujoco.mjtTrn.mjTRN_JOINT):
            continue
        joint = int(model.actuator_trnid[actuator, 0])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint) or ""
        label = repr(name) if name else str(joint)
        if int(model.jnt_type[joint]) not in scalar:
            raise AdapterError(f"joint {label}: not a hinge or slide joint; OMO commands scalar joints")
        if not name:
            raise AdapterError(f"joint {label}: has no name; OMO commands joints by name")
        if name in read:
            raise AdapterError(
                f"joint {name!r}: driven by actuators {read[name][0].actuator} and {actuator}; "
                "OMO needs one actuator per joint"
            )
        _require_direct_torque(mujoco, model, actuator, name)
        entry = Actuation(
            actuator, int(model.jnt_qposadr[joint]), int(model.jnt_dofadr[joint])
        )
        read[name] = (entry, _joint_limits(model, joint, actuator))
    if not read:
        raise AdapterError("the model has no joint actuator; nothing to control")
    return read


def _require_direct_torque(mujoco, model, actuator: int, name: str) -> None:
    """OMO writes a joint torque, so the actuator must map ``ctrl`` to that
    torque one to one. Anything else — a position servo, a gear, a filter —
    would apply its own transform on top of the command."""
    direct = (
        int(model.actuator_dyntype[actuator]) == int(mujoco.mjtDyn.mjDYN_NONE)
        and int(model.actuator_gaintype[actuator]) == int(mujoco.mjtGain.mjGAIN_FIXED)
        and float(model.actuator_gainprm[actuator, 0]) == 1.0
        and int(model.actuator_biastype[actuator]) == int(mujoco.mjtBias.mjBIAS_NONE)
        and float(model.actuator_gear[actuator, 0]) == 1.0
    )
    if not direct:
        raise AdapterError(
            f"actuator {actuator} of joint {name!r}: not a direct torque actuator; "
            "use <motor>, so the torque OMO writes is the joint torque"
        )


def _joint_limits(model, joint: int, actuator: int) -> JointLimits:
    position = _range(model.jnt_range[joint]) if model.jnt_limited[joint] else None
    spans = []
    if model.actuator_ctrllimited[actuator]:
        spans.append(model.actuator_ctrlrange[actuator])
    if model.actuator_forcelimited[actuator]:
        spans.append(model.actuator_forcerange[actuator])
    effort = None
    if spans:
        effort = Range(max(float(span[0]) for span in spans), min(float(span[1]) for span in spans))
    return JointLimits(position=position, effort=effort)


def _range(span) -> Range:
    return Range(float(span[0]), float(span[1]))


def _read_imu(mujoco, model, spec: ImuSensors | None) -> dict[str, slice] | None:
    if spec is None:
        return None
    kinds = {
        "gyro": mujoco.mjtSensor.mjSENS_GYRO,
        "accelerometer": mujoco.mjtSensor.mjSENS_ACCELEROMETER,
        "orientation": mujoco.mjtSensor.mjSENS_FRAMEQUAT,
    }
    window = {}
    for field, kind in kinds.items():
        name = getattr(spec, field)
        if name is None:
            if field == "orientation":
                continue
            raise AdapterError(f"IMU {field}: no sensor named")
        sensor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
        if sensor < 0:
            raise AdapterError(f"IMU sensor {name!r}: not in the model")
        if int(model.sensor_type[sensor]) != int(kind):
            raise AdapterError(f"IMU sensor {name!r}: not a {field} sensor")
        start = int(model.sensor_adr[sensor])
        window[field] = slice(start, start + int(model.sensor_dim[sensor]))
    return window


def _read(values, window: slice) -> tuple[float, ...]:
    return tuple(float(value) for value in values[window])


def _finite(*values: float) -> bool:
    return all(math.isfinite(value) for value in values)
