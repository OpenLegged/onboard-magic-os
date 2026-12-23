"""MuJoCo simulation adapter: the single actuator entry of a simulated robot.

The adapter wraps an existing ``MjModel``/``MjData`` pair, so a controller
reading that state sees exactly what the adapter produced. It alone writes
``data.ctrl`` and advances physics. Every physics substep it evaluates the
active command once on the current state, writes ctrl, then steps:
``position_pd`` is computed per substep, here and nowhere else. It never
edits joint state — a reset is a separate call, not a command.

The adapter clock is simulated time (``data.time``), so in a lockstep run a
command's expiry is exact. Native actuators execute their MJCF dynamics.
With no valid command, actuation is disabled for those substeps.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Mapping
from dataclasses import dataclass

from .._errors import AdapterError
from ..contract import (
    ACTIVE,
    EFFORT,
    FAULT,
    IDLE,
    MODES,
    MUJOCO_CTRL,
    SIM_DATA_CORE,
    SIM_DATA_SHAPES,
    STOP,
    STOPPED,
    Actuation,
    CommandFrame,
    Gate,
    ImuSample,
    InputStatus,
    JointLimits,
    JointSample,
    PeriodReport,
    Range,
    Receipt,
    RobotState,
    Target,
    check_frame,
    torque,
)
from ..torque_speed import TorqueSpeed
from .commands import PresetLimits, Slew, control_units


@dataclass(frozen=True)
class ImuSensors:
    """Named MuJoCo sensors the state's IMU sample is read from.
    ``orientation`` is a 4-component quaternion sensor, (w, x, y, z)."""

    gyro: str
    accelerometer: str
    orientation: str | None = None


class SimAdapter:
    #: The project and this adapter share one MuJoCo state: nothing to mirror.
    remote = False

    def __init__(
        self,
        model,
        data,
        *,
        target_id: str = "sim",
        decimation: int = 1,
        imu: ImuSensors | None = None,
        torque_speed: Mapping[str, TorqueSpeed] | None = None,
        preset_limits: PresetLimits | None = None,
        limit_pd_target_to_joint_range: bool = True,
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
        read, self.modes = read_joints(mujoco, model)
        self.actuation: Mapping[str, Actuation] = {name: entry for name, (entry, _) in read.items()}
        self.limits: Mapping[str, JointLimits] = {name: limits for name, (_, limits) in read.items()}
        self._preset = preset_limits
        self._slew = Slew(preset_limits)
        if preset_limits:
            if not preset_limits.joints.keys() <= read.keys():
                raise AdapterError("preset jointNames must match the actuator joints")
            self.limits = {
                name: limit.intersect(preset_limits.joints[name]) if name in preset_limits.joints else limit
                for name, limit in self.limits.items()
            }
        if type(limit_pd_target_to_joint_range) is not bool:
            raise AdapterError("limit_pd_target_to_joint_range must be a boolean")
        if not limit_pd_target_to_joint_range and self.modes == MODES:
            # Only the command range changes. MuJoCo still constrains the
            # physical joint and the drive still enforces the torque bounds.
            self.limits = {name: dataclasses.replace(limit, position=None)
                           for name, limit in self.limits.items()}
        self._raw_effort_scales = {}
        if torque_speed is not None:
            if len(read) != model.nu:
                raise AdapterError("torque_speed requires direct joint torque actuators")
            # Presets cover all joints of each *declaring* robot. Other
            # robots in a composed model may have no curve at all.
            covered = torque_speed.keys() <= read.keys() if preset_limits else torque_speed.keys() == read.keys()
            if not covered or any(not isinstance(c, TorqueSpeed) for c in torque_speed.values()):
                raise AdapterError("torque_speed requires one curve per actuated joint")
            if self.modes == (MUJOCO_CTRL,):
                for name in torque_speed:
                    units = preset_limits.units.get(name) if preset_limits else None
                    if units is None:
                        # Legacy curves without nested limits still require a
                        # known motor or servo transmission.
                        units = control_units(mujoco, model, read[name][0].actuator, 1)
                    if units[0] == "effort":
                        self._raw_effort_scales[name] = units[1]
        self._curves = dict(torque_speed) if torque_speed is not None else None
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
            self.target_id, self._generation, self.modes, self.limits,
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
                float(data.qfrc_actuator[entry.dof] if self.modes == (MUJOCO_CTRL,)
                      else data.ctrl[entry.actuator]),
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
            self.target_id, self._generation, self._periods, self.time, self._status,
            joints, tuple(inputs), sample, self._reason,
        )

    def snapshot(self, *, fields=()) -> RobotState:
        """Copy the simulator's control-boundary samples, including requested query buffers."""
        requested = set(fields)
        if unknown := requested.difference(SIM_DATA_SHAPES):
            raise AdapterError(f"unknown simulation fields: {sorted(unknown)}")
        velocities = {}
        if any(name.startswith("body_") for name in requested):
            from botlab.observations import derived_body_velocities

            velocities = derived_body_velocities(self.model, self.data)
        return dataclasses.replace(
            self.state(),
            qpos=tuple(float(x) for x in self.data.qpos),
            qvel=tuple(float(x) for x in self.data.qvel),
            sim_data={
                name: tuple(map(float, (velocities[name] if name in velocities else getattr(self.data, name)).flat))
                for name in SIM_DATA_SHAPES if name in SIM_DATA_CORE or name in requested
            },
            session=self.session,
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
        # A transport repeat only takes a new sequence. The original deadline
        # and reference distinguish it from a new, possibly identical policy tick.
        previous = self._active
        if previous is None or frame.expires_at != previous.expires_at or frame.targets != previous.targets:
            try:
                if frame.mode == MUJOCO_CTRL and self._preset:
                    for name, target in frame.targets:
                        self._preset.checked(name, target)
                self._slew.accept(frame.targets, now)
            except AdapterError as exc:
                return Receipt(False, frame.sequence, str(exc), now)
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
        if self._imu is not None and self.modes == MODES:
            # A direct-drive device emulator can request a synchronous IMU.
            # Native simulations always report the actual mj_step sample.
            self._mujoco.mj_forward(self.model, self.data)
        return PeriodReport(self._periods, self.time, self._status, self._reason)

    def release(self) -> None:
        """Hand control back: the command ends and the session unbinds."""
        self._end(STOPPED, "control released")
        self._slew.reset()
        self._session = None
        self._last_sequence = -1

    def reset(self) -> int:
        """Start a new generation: control is released and the command
        forgotten. Restoring the physics state is the model owner's call."""
        self._generation += 1
        self._end(IDLE, None)
        self._slew.reset()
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

    def _native_step_disabled(self):
        # ctrl=0 would drive a position servo toward zero. Suppress
        # actuation for this step only, including any filter state.
        flags = self.model.opt.disableflags
        try:
            self.model.opt.disableflags = flags | int(self._mujoco.mjtDisableBit.mjDSBL_ACTUATION)
            self._mujoco.mj_step(self.model, self.data)
        finally:
            self.model.opt.disableflags = flags

    def _substep(self) -> None:
        data = self.data
        active = self._active
        if active is not None and self.time >= active.expires_at:
            self._end(STOPPED, f"command {active.sequence} expired at {active.expires_at:g} s")
            active = None
        if self.modes == (MUJOCO_CTRL,):
            if active is None:
                self._native_step_disabled()
            else:
                for name, entry in self.actuation.items():
                    value = self._targets[name].ctrl
                    if name in self._raw_effort_scales and value:
                        scale = self._raw_effort_scales[name]
                        bounds = self.limits[name].effort
                        try:
                            value = self._curves[name].clip(
                                value * scale, float(data.qvel[entry.dof]),
                                bounds.low if bounds else None, bounds.high if bounds else None,
                            ) / scale
                        except AdapterError as exc:
                            self._end(FAULT, f"joint {name!r}: {exc}; motors are off")
                            self._native_step_disabled()
                            return
                    data.ctrl[entry.actuator] = value
                self._mujoco.mj_step(self.model, data)
            return
        torques = {}
        for name, entry in self.actuation.items():
            if active is None:
                torques[entry.actuator] = 0.0
                continue
            target = self._targets[name]
            velocity = float(data.qvel[entry.dof])
            value = torque(active.mode, target, float(data.qpos[entry.qpos]), velocity)
            try:
                if not math.isfinite(value):
                    raise AdapterError("torque is not finite")
                if self._curves is not None and name in self._curves:
                    # Re-evaluate on this substep's velocity, never on the previous ctrl.
                    curve = self._curves[name]
                    if active.mode == EFFORT:
                        bounds = self.limits[name].effort
                        value = (curve.clip(value, velocity) if bounds is None
                                 else curve.clip(value, velocity, bounds.low, bounds.high))
                    else:
                        value = curve.clip(value, velocity, target.tau_min, target.tau_max)
            except AdapterError as exc:
                self._end(FAULT, f"joint {name!r}: {exc}; motors are off")
                torques = {item.actuator: 0.0 for item in self.actuation.values()}
                break
            torques[entry.actuator] = value
        for actuator, value in torques.items():
            data.ctrl[actuator] = value
        self._mujoco.mj_step(self.model, data)


def read_joints(mujoco, model, *, names=None) -> tuple[dict[str, tuple[Actuation, JointLimits]], tuple[str, ...]]:
    """A raw control vector has one meaning across both ends of a simulation.
    Only a model made entirely of unit torque drives can take joint torques."""
    scalar = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))
    read: dict[str, tuple[Actuation, JointLimits]] = {}
    modes = MODES
    for actuator in range(model.nu):
        if int(model.actuator_trntype[actuator]) != int(mujoco.mjtTrn.mjTRN_JOINT):
            continue
        joint = int(model.actuator_trnid[actuator, 0])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint) or ""
        if names is not None and name not in names:
            continue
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
        direct = _direct_torque(mujoco, model, actuator)
        if not direct:
            modes = (MUJOCO_CTRL,)
        entry = Actuation(
            actuator, int(model.jnt_qposadr[joint]), int(model.jnt_dofadr[joint])
        )
        read[name] = (entry, _joint_limits(model, joint, actuator, direct))
    if not read:
        raise AdapterError("the model has no joint actuator; nothing to control")
    return read, modes


def _direct_torque(mujoco, model, actuator: int) -> bool:
    return (
        int(model.actuator_dyntype[actuator]) == int(mujoco.mjtDyn.mjDYN_NONE)
        and int(model.actuator_gaintype[actuator]) == int(mujoco.mjtGain.mjGAIN_FIXED)
        and float(model.actuator_gainprm[actuator, 0]) == 1.0
        and int(model.actuator_biastype[actuator]) == int(mujoco.mjtBias.mjBIAS_NONE)
        and float(model.actuator_gear[actuator, 0]) == 1.0
    )


def _joint_limits(model, joint: int, actuator: int, direct: bool) -> JointLimits:
    position = _range(model.jnt_range[joint]) if model.jnt_limited[joint] else None
    if not direct:
        return JointLimits(position=position)
    spans = []
    if model.jnt_actfrclimited[joint]:
        spans.append(model.jnt_actfrcrange[joint])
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
