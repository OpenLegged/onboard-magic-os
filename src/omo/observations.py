"""Bind a measured state to the graph, without stepping an engine.

The simulator owns all dynamic state, including samples taken before the
last integration. A recording of a real robot has only its declared
measurements. Check the distinction before the first inference.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType, SimpleNamespace

from ._errors import AdapterError
from .contract import ACTIVE, IDLE, PROJECT_MODES, SIM_DATA_SHAPES, RobotState
from .hil_subscription import HilSubscription

_IMU = {"obs-base-ang-vel", "obs-projected-gravity", "obs-imu"}
_MEASURED = _IMU | {"obs-actions", "obs-dof-pos", "obs-dof-vel", "obs-constant", "obs-commands"}


def _unit_quaternion(values):
    return len(values) == 4 and math.isclose(math.hypot(*values), 1.0, abs_tol=1e-4)


def _set_controls(samples):
    from botlab._runtime import _command_input

    by_type = {sample["type"]: sample for sample in samples}
    _command_input.set_pressed_keys(by_type.get("keys", {}).get("pressed", ()))
    _command_input.set_gamepads(by_type.get("gamepad", {}).get("pads", ()))
    touch = by_type.get("touch", {})
    _command_input.set_touch(touch.get("active", False), touch.get("pressed", ()))


@dataclass(frozen=True)
class _SimulationData:
    """Read-only view for SDK observation readers. No physics or cached samples."""

    qpos: tuple[float, ...]
    qvel: tuple[float, ...]
    time: float
    fields: Mapping[str, tuple[float, ...]]

    def __getattr__(self, name):
        if name in self.fields:
            return self.fields[name]
        # The last-action reader probes ctrl for its length only, and falls
        # back to model.nu. Explicit queries are checked before any reader.
        if name == "ctrl" or name not in SIM_DATA_SHAPES:
            raise AttributeError(name)
        raise AdapterError(f"missing simulation field sim_data.{name}")


class Observations:
    def __init__(self, model, layout, bindings, *, web=False):
        import mujoco

        self.model = model
        self.layout = layout
        self.bindings = bindings
        self._browser_input = False
        self._unmeasured = []
        self._needs_imu = False
        self._quaternions = []
        self._missing = []
        for joint in range(model.njnt):
            kind = model.jnt_type[joint]
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint)
            if kind == mujoco.mjtJoint.mjJNT_FREE:
                self._quaternions.append(model.jnt_qposadr[joint] + 3)
                if joint == 0:
                    continue
            if kind == mujoco.mjtJoint.mjJNT_BALL:
                self._quaternions.append(model.jnt_qposadr[joint])
            if name not in layout.actuation:
                self._missing.append(name or f"joint {joint}")
        # Match the SDK readers: a floating base supplies its own position,
        # orientation and velocity in qpos/qvel. A fixed base needs body data.
        free = model.njnt > 0 and model.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
        self.subscription = HilSubscription(model, bindings, web=web, free=free)
        self.sim_fields = self.subscription.fields
        for binding in bindings:
            kind, config = binding["type"], binding["data"]
            query = config.get("query")
            if kind in _IMU:
                self._needs_imu = True
            pose = kind == "obs-commands" and config.get("poseVelocityCommand") in (True, "true", 1, "1")
            body = config.get("targetKind") == "body" or config.get("gravityTargetKind") == "body"
            if binding["nodeId"] in self.subscription.sensors:
                self._unmeasured.append(query or kind)
                continue
            if kind == "obs-projected-gravity" and body:
                self.sim_fields.add("xquat")
            if pose and not free:
                self.sim_fields.update(("xpos", "xquat"))
            if config.get("imuSensors") is True and model.nsensor and (kind in _IMU or kind == "obs-base-lin-vel"):
                self.sim_fields.add("sensordata")
            if not free:
                if kind == "obs-imu" or (kind == "obs-projected-gravity" and not body):
                    self.sim_fields.add("xquat")
                if kind in ("obs-base-lin-vel", "obs-base-ang-vel", "obs-imu"):
                    self.sim_fields.add("cvel")
                if kind == "obs-base-height":
                    self.sim_fields.add("xpos")
            if kind not in _MEASURED or body or pose:
                self._unmeasured.append(query or kind)

    def validate(self, state: RobotState, *, simulation: bool, before_subscription: bool = False) -> dict:
        layout = self.layout.actuation
        if not simulation and (state.sensors is not None or state.parameters is not None):
            raise AdapterError("browser observations require a simulation state")
        samples = {} if before_subscription else self.subscription.read(state.sensors)
        if state.controls is not None:
            if not simulation:
                raise AdapterError("browser controls require a simulation state")
            from botlab._runtime._display import parse_input_snapshot

            try:
                parse_input_snapshot(state.controls)
            except (ValueError, OverflowError) as error:
                raise AdapterError(f"invalid simulation controls: {error}") from error
        if (not isinstance(state.target_id, str) or not state.target_id
                or any(type(n) is not int or n < 0 for n in (state.generation, state.sequence))
                or (state.session is not None and (not isinstance(state.session, str) or not state.session))):
            raise AdapterError("invalid target, generation, sequence or session")
        if not math.isfinite(state.stamp) or state.stamp < 0:
            raise AdapterError("state timestamp must be finite and non-negative")
        valid = {item.name: item.valid for item in state.inputs}
        if len(valid) != len(state.inputs) or not valid.get("joint_state"):
            raise AdapterError("state must include one valid joint_state input")
        for item in state.inputs:
            if not item.valid:
                raise AdapterError(f"input {item.name!r} is not valid")
        names = sorted(sample.name for sample in state.joints)
        if names != sorted(layout):
            raise AdapterError(f"the state names {names} and the adapter declares {sorted(layout)}")
        if state.imu is not None:
            imu = state.imu
            if not (valid.get("imu") and _unit_quaternion(imu.orientation)
                    and len(imu.angular_velocity) == len(imu.linear_acceleration) == 3
                    and all(map(math.isfinite, (*imu.angular_velocity, *imu.linear_acceleration)))):
                raise AdapterError("invalid IMU orientation, gyroscope or acceleration")
        elif "imu" in valid:
            raise AdapterError("IMU declared valid but no IMU sample was provided")
        if simulation:
            # Until the reset request identifies the robot, the page may
            # also include trailing scene joints (e.g. a ball's free joint).
            if (state.qpos is None or state.qvel is None
                    or len(state.qpos) < self.model.nq or len(state.qvel) < self.model.nv
                    or (not before_subscription and (len(state.qpos), len(state.qvel)) !=
                        (self.model.nq, self.model.nv))):
                raise AdapterError(
                    f"simulation requires full qpos[{self.model.nq}] and qvel[{self.model.nv}]"
                    " including floating base and passive joints"
                )
            if not all(map(math.isfinite, (*state.qpos, *state.qvel))):
                raise AdapterError("non-finite simulation coordinates")
            fields = {} if state.sim_data is None else state.sim_data
            if not isinstance(fields, Mapping):
                raise AdapterError("sim_data must be a mapping")
            # Before reset even the core arrays may belong to a different project.
            required = set() if before_subscription else self.sim_fields
            if missing := required.difference(fields):
                raise AdapterError("missing simulation fields: " + ", ".join(f"sim_data.{k}" for k in sorted(missing)))
            for name, values in fields.items():
                if name not in SIM_DATA_SHAPES:
                    raise AdapterError(f"unknown simulation field sim_data.{name}")
                dimension, width = SIM_DATA_SHAPES[name]
                size = getattr(self.model, dimension) * width
                if (not isinstance(values, tuple) or (not before_subscription and len(values) != size)
                        or not all(map(math.isfinite, values))):
                    raise AdapterError(f"simulation requires finite sim_data.{name}[{size}]")
            if any(not _unit_quaternion(state.qpos[i:i + 4]) for i in self._quaternions):
                raise AdapterError("invalid floating base or ball-joint quaternion")
        else:
            if state.sim_data is not None or self.layout.mode in PROJECT_MODES:
                raise AdapterError("MuJoCo buffers require a simulation state")
            if self._missing:
                raise AdapterError("missing measured passive joints: " + ", ".join(self._missing))
            if self._unmeasured:
                raise AdapterError("missing measured observations: " + ", ".join(self._unmeasured))
            if self._needs_imu and state.imu is None:
                raise AdapterError("this project requires a measured IMU")
        for joint in state.joints:
            entry = layout[joint.name]
            if not all(map(math.isfinite, (joint.position, joint.velocity, joint.effort))):
                raise AdapterError(f"non-finite sample for joint {joint.name!r}")
            if simulation and (
                state.qpos[entry.qpos] != joint.position or state.qvel[entry.dof] != joint.velocity
            ):
                raise AdapterError(f"joint {joint.name!r} disagrees with the supplied coordinates")

        return samples

    def values(self) -> dict[str, list[float]]:
        """Copy the current graph inputs for numerical comparison."""
        return {b["nodeId"]: b["processor"].output_buffers[0].tolist() for b in self.bindings}

    def fill(self, state, last_action, parameters, *, simulation):
        import numpy as np

        samples = self.validate(state, simulation=simulation)
        if state.status not in (IDLE, ACTIVE):
            raise AdapterError(f"cannot compute from a {state.status} state")
        model = self.model
        if simulation:
            data = _SimulationData(state.qpos, state.qvel, state.stamp, MappingProxyType(state.sim_data or {}))
        else:
            data = SimpleNamespace(
                qpos=np.full(model.nq, np.nan), qvel=np.full(model.nv, np.nan),
            )
            for joint in state.joints:
                entry = self.layout.actuation[joint.name]
                data.qpos[entry.qpos], data.qvel[entry.dof] = joint.position, joint.velocity
        context = {"model": model, "data": data, "last_action": last_action, "parameters": parameters}
        if samples:
            context["samples"] = samples
        if state.controls is not None:
            # Input sources are shared by the native runtime. Scope raw
            # samples to this observation pass, retaining normal node ramps.
            self._browser_input = True
            try:
                _set_controls(state.controls)
                self._fill_bindings(state, context)
            finally:
                _set_controls(())
        else:
            self._fill_bindings(state, context)

    def release_controls(self):
        if self._browser_input:
            from botlab._runtime._command_input import release_command_node

            for binding in self.bindings:
                if binding["type"] == "obs-commands":
                    release_command_node(binding["nodeId"])
            self._browser_input = False

    def _fill_bindings(self, state, context):
        import numpy as np

        from botlab._runtime._observations import fill_observation
        from botlab._runtime._observations._kinematics import projected_gravity_from_quaternion
        from botlab._runtime._observations._values import transform_vector

        samples = context.get("samples", {})
        for binding in self.bindings:
            if binding["nodeId"] in samples:
                # The page has already run the reader, including user transforms.
                binding["processor"].set_data_all(samples[binding["nodeId"]])
                continue
            kind = binding["type"]
            if (state.imu is not None and kind in _IMU and binding["data"].get("targetKind") != "body"
                    and binding["data"].get("gravityTargetKind") != "body"):
                imu = state.imu
                if kind == "obs-imu":
                    vector = (*imu.orientation, *imu.angular_velocity)
                elif kind == "obs-base-ang-vel":
                    vector = imu.angular_velocity
                else:
                    vector = projected_gravity_from_quaternion(imu.orientation)
                binding["processor"].set_data(transform_vector(np.asarray(vector, dtype=np.float32), binding["data"]))
            else:
                fill_observation(binding, context)
