"""Bind a measured state to the graph, without stepping an engine.

A simulator can provide generalized coordinates. A recording of a real robot
has only its declared measurements: an IMU does not measure absolute position
or base velocity. Check the distinction before the first inference.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

from ._errors import AdapterError
from .contract import ACTIVE, IDLE, RobotState

_IMU = {"obs-base-ang-vel", "obs-projected-gravity", "obs-imu"}
_MEASURED = _IMU | {"obs-actions", "obs-dof-pos", "obs-dof-vel", "obs-constant", "obs-commands"}


def _unit_quaternion(values):
    return len(values) == 4 and math.isclose(math.hypot(*values), 1.0, abs_tol=1e-4)


class Observations:
    def __init__(self, model, layout, bindings):
        import mujoco

        from botlab._runtime._observations._queries import _ROW_QUERIES, SNAPSHOT_FIELDS

        self.model = model
        self.layout = layout
        self.bindings = bindings
        self._mirror = None
        self._needs_forward = False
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
        for binding in bindings:
            kind, config = binding["type"], binding["data"]
            query = config.get("query")
            if kind == "obs-mujoco-query" and query in _ROW_QUERIES:
                field = _ROW_QUERIES[query][1]
                if field in SNAPSHOT_FIELDS:
                    raise AdapterError(f"{query} requires unavailable contact snapshot {field}")
            if kind in ("obs-camera", "obs-height-scan"):
                raise AdapterError(f"{kind} needs an external sensor stream not supplied by this backend")
            if kind in _IMU:
                self._needs_imu = True
            pose = kind == "obs-commands" and config.get("poseVelocityCommand") in (True, "true", 1, "1")
            if kind not in _MEASURED or kind in _IMU or pose:
                self._needs_forward = True
            if (kind not in _MEASURED or config.get("targetKind") == "body"
                    or config.get("gravityTargetKind") == "body" or pose):
                self._unmeasured.append(query or kind)

    def validate(self, state: RobotState, *, simulation: bool) -> None:
        layout = self.layout.actuation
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
            if state.qpos is None or state.qvel is None or (
                len(state.qpos), len(state.qvel)
            ) != (self.model.nq, self.model.nv):
                raise AdapterError(
                    f"simulation requires full qpos[{self.model.nq}] and qvel[{self.model.nv}]"
                    " including floating base and passive joints"
                )
            if not all(map(math.isfinite, (*state.qpos, *state.qvel))):
                raise AdapterError("non-finite simulation coordinates")
            if any(not _unit_quaternion(state.qpos[i:i + 4]) for i in self._quaternions):
                raise AdapterError("invalid floating base or ball-joint quaternion")
        else:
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

    def values(self) -> dict[str, list[float]]:
        """Copy the current graph inputs for numerical comparison."""
        return {b["nodeId"]: b["processor"].output_buffers[0].tolist() for b in self.bindings}

    def fill(self, state, last_action, parameters, *, simulation):
        import numpy as np

        from botlab._runtime._observations import fill_observation
        from botlab._runtime._observations._kinematics import projected_gravity_from_quaternion
        from botlab._runtime._observations._values import transform_vector

        self.validate(state, simulation=simulation)
        if state.status not in (IDLE, ACTIVE):
            raise AdapterError(f"cannot compute from a {state.status} state")
        model = self.model
        if simulation and self._needs_forward:
            import mujoco

            if self._mirror is None:
                self._mirror = mujoco.MjData(model)
            data = self._mirror
            data.time = state.stamp
            data.qpos[:] = state.qpos
            data.qvel[:] = state.qvel
            for joint in state.joints:
                data.ctrl[self.layout.actuation[joint.name].actuator] = joint.effort
            # Derive kinematics and model sensor readings in a scratch buffer.
            # Only the backend advances time or modifies the simulation.
            mujoco.mj_forward(model, data)
        else:
            data = SimpleNamespace(
                qpos=np.full(model.nq, np.nan), qvel=np.full(model.nv, np.nan), ctrl=np.empty(model.nu),
            )
            if simulation:
                data.qpos[:] = state.qpos
                data.qvel[:] = state.qvel
            for joint in state.joints:
                entry = self.layout.actuation[joint.name]
                data.qpos[entry.qpos], data.qvel[entry.dof] = joint.position, joint.velocity
                data.ctrl[entry.actuator] = joint.effort
        context = {"model": model, "data": data, "last_action": last_action, "parameters": parameters}
        for binding in self.bindings:
            kind = binding["type"]
            if state.imu is not None and kind in _IMU and binding["data"].get("targetKind") != "body":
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
