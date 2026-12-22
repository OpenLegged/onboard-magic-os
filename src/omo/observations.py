"""Bind a measured state to the graph, without stepping an engine.

The simulator owns all dynamic state, including samples taken before the
last integration. A recording of a real robot has only its declared
measurements. Check the distinction before the first inference.
"""

from __future__ import annotations

import math
import operator
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType, SimpleNamespace
from typing import TYPE_CHECKING

from botlab.compat import zip

from ._errors import AdapterError
from .contract import ACTIVE, IDLE, MUJOCO_CTRL, SIM_DATA_SHAPES, RobotState
from .hil_subscription import HilSubscription

if TYPE_CHECKING:
    from numpy import ndarray

_IMU = {"obs-base-ang-vel", "obs-projected-gravity", "obs-imu"}
_same_object = operator.is_

# numpy and botlab-python's reader are imported on first use, once: importing this module
# stays light, and a step does not pay for an import statement per call. (The wire's tuples
# stay in Python: turning a tuple of floats into an array costs, per value, about what
# checking it in Python does — measured on an i7-13790F, Python 3.10, numpy 2.2: 187 values
# take 1.5 us in Python against 2.6 us through numpy.)
_numpy = None
_sdk = None


def _arrays():
    global _numpy
    if _numpy is None:
        import numpy
        _numpy = numpy
    return _numpy


def _reader():
    global _sdk
    if _sdk is None:
        from botlab.observations import (
            fill_observation,
            projected_gravity_from_quaternion,
            transform_vector,
        )
        _sdk = fill_observation, projected_gravity_from_quaternion, transform_vector
    return _sdk


def _unit_quaternion(values):
    return len(values) == 4 and math.isclose(math.hypot(*values), 1.0, abs_tol=1e-4)


def _finite_coordinates(values):
    return all(map(math.isfinite, values))


@dataclass(frozen=True)
class _SimulationData:
    """Read-only view for SDK observation readers. No physics or cached samples."""

    qpos: ndarray
    qvel: ndarray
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
        self.web = web
        self._quaternions = []
        free_roots = {}
        for joint in range(model.njnt):
            kind = model.jnt_type[joint]
            if kind == mujoco.mjtJoint.mjJNT_FREE:
                offset = int(model.jnt_qposadr[joint])
                free_roots[offset] = int(model.jnt_dofadr[joint])
                self._quaternions.append(offset + 3)
            if kind == mujoco.mjtJoint.mjJNT_BALL:
                self._quaternions.append(model.jnt_qposadr[joint])
        # Match the SDK readers: a floating base supplies its own position,
        # orientation and velocity in qpos/qvel. A fixed base needs body data.
        self.subscription = HilSubscription(model, bindings, web=web, free_roots=free_roots)
        self.sim_fields = self.subscription.fields
        for binding in bindings:
            kind, config = binding["type"], binding["data"]
            pose = kind == "obs-commands" and config.get("poseVelocityCommand") in (True, "true", 1, "1")
            body = config.get("targetKind") == "body" or config.get("gravityTargetKind") == "body"
            if binding["nodeId"] in self.subscription.sources:
                continue
            free = binding.get("qposOffset", 0) in free_roots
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
        self._free_roots = free_roots
        # What every simulation field of this model counts: read from the model once.
        self._sizes = {name: getattr(model, dimension) * width
                       for name, (dimension, width) in SIM_DATA_SHAPES.items()}
        self._measurement_bindings = None
        self._readers = ()
        self._plan = None
        if web:
            self._prepare_readers(measured=False)
        else:
            self._joint_names = tuple(layout.actuation)
            self._joint_entries = tuple(layout.actuation.values())

    def _prepare_readers(self, *, measured):
        from ._prepared import prepare_reader

        self._readers = tuple(
            None if b["nodeId"] in self.subscription.sources else
            prepare_reader(b, self.model, self._free_roots, measured=measured)
            for b in self.bindings
        )
        self._plan = None

    def validate_controls(self, controls, *, simulation):
        if not simulation:
            raise AdapterError("browser controls require a simulation state")
        from botlab.display import parse_input_snapshot

        try:
            parse_input_snapshot(controls)
        except (ValueError, OverflowError) as error:
            raise AdapterError(f"invalid simulation controls: {error}") from error
        self._browser_input = True

    def validate(self, state: RobotState, *, simulation: bool) -> dict:
        if simulation and state.measurements is not None:
            raise AdapterError("hardware measurements require a measured state")
        if not simulation and (self.web or state.sensors is not None or state.parameters is not None):
            raise AdapterError("browser observations require a simulation state")
        samples = self.subscription.read(state.sensors)
        if (not isinstance(state.target_id, str) or not state.target_id
                or any(type(n) is not int or n < 0 for n in (state.generation, state.sequence))
                or (state.session is not None and (not isinstance(state.session, str) or not state.session))):
            raise AdapterError("invalid target, generation, sequence or session")
        if not math.isfinite(state.stamp) or state.stamp < 0:
            raise AdapterError("state timestamp must be finite and non-negative")
        valid = {item.name: item.valid for item in state.inputs}
        required_input = "simulation" if self.web else "joint_state"
        if len(valid) != len(state.inputs) or not valid.get(required_input):
            raise AdapterError(f"state must include one valid {required_input} input")
        for item in state.inputs:
            if not item.valid:
                raise AdapterError(f"input {item.name!r} is not valid")
        if self.web and (state.joints or state.imu is not None):
            raise AdapterError("browser samples carry simulation buffers only")
        if simulation:
            if (state.qpos is None or state.qvel is None
                    or len(state.qpos) != self.model.nq or len(state.qvel) != self.model.nv):
                raise AdapterError(
                    f"simulation requires full qpos[{self.model.nq}] and qvel[{self.model.nv}]"
                    " including floating base and passive joints"
                )
            if not _finite_coordinates(state.qpos) or not _finite_coordinates(state.qvel):
                raise AdapterError("non-finite simulation coordinates")
            fields = {} if state.sim_data is None else state.sim_data
            if not isinstance(fields, Mapping):
                raise AdapterError("sim_data must be a mapping")
            if missing := self.sim_fields.difference(fields):
                raise AdapterError("missing simulation fields: " + ", ".join(f"sim_data.{k}" for k in sorted(missing)))
            for name, values in fields.items():
                size = self._sizes.get(name)
                if size is None:
                    raise AdapterError(f"unknown simulation field sim_data.{name}")
                if (not isinstance(values, tuple) or len(values) != size
                        or not _finite_coordinates(values)):
                    raise AdapterError(f"simulation requires finite sim_data.{name}[{size}]")
            if any(not _unit_quaternion(state.qpos[i:i + 4]) for i in self._quaternions):
                raise AdapterError("invalid floating base or ball-joint quaternion")
        if not self.web:
            self._validate_joint_sample(state, valid, simulation)
        return samples

    def _validate_joint_sample(self, state, valid, simulation):
        layout = self.layout.actuation
        names = tuple(sample.name for sample in state.joints)
        if names != self._joint_names:
            if sorted(names) != sorted(layout):
                raise AdapterError(f"the state names {sorted(names)} and the adapter declares {sorted(layout)}")
            self._joint_names = names
            self._joint_entries = tuple(layout[name] for name in names)
        if state.imu is not None:
            imu = state.imu
            if not (valid.get("imu") and _unit_quaternion(imu.orientation)
                    and len(imu.angular_velocity) == len(imu.linear_acceleration) == 3
                    and all(map(math.isfinite, (*imu.angular_velocity, *imu.linear_acceleration)))):
                raise AdapterError("invalid IMU orientation, gyroscope or acceleration")
        elif "imu" in valid:
            raise AdapterError("IMU declared valid but no IMU sample was provided")
        if not simulation:
            if state.sim_data is not None or self.layout.mode == MUJOCO_CTRL:
                raise AdapterError("MuJoCo buffers require a simulation state")
            # The first measured frame selects the available metrics. Reset
            # can select a different binding list (e.g. a recording with IMU).
            if self._measurement_bindings is not self.bindings:
                from .real.measurements import sensor_sizes, validate_measurements

                self._needs_imu = validate_measurements(self.model, self.bindings, layout)
                self._sensor_sizes = sensor_sizes(self.bindings)
                self._prepare_readers(measured=True)
                self._measurement_bindings = self.bindings
            if self._needs_imu and state.imu is None:
                raise AdapterError("this project requires a measured IMU")
            if self._sensor_sizes or state.measurements is not None:
                from .real.measurements import validate_vectors

                validate_vectors(state.measurements, self._sensor_sizes)
        for joint, entry in zip(state.joints, self._joint_entries, strict=True):
            if not (math.isfinite(joint.position) and math.isfinite(joint.velocity) and math.isfinite(joint.effort)):
                raise AdapterError(f"non-finite sample for joint {joint.name!r}")
            if simulation and (
                state.qpos[entry.qpos] != joint.position or state.qvel[entry.dof] != joint.velocity
            ):
                raise AdapterError(f"joint {joint.name!r} disagrees with the supplied coordinates")

    def values(self) -> dict[str, list[float]]:
        """Copy the current graph inputs for numerical comparison."""
        return {b["nodeId"]: b["processor"].output_buffers[0].tolist() for b in self.bindings}

    def fill(self, state, last_action, parameters, *, simulation):
        np = _arrays()

        samples = self.validate(state, simulation=simulation)
        if state.status not in (IDLE, ACTIVE):
            raise AdapterError(f"cannot compute from a {state.status} state")
        model = self.model
        if simulation:
            # All SDK readers share this frame. Convert the wire tuples once,
            # keeping the snapshot read-only even when a reader takes a view.
            qpos = np.array(state.qpos, dtype=np.float64)
            qvel = np.array(state.qvel, dtype=np.float64)
            qpos.flags.writeable = qvel.flags.writeable = False
            data = _SimulationData(qpos, qvel, state.stamp, MappingProxyType(state.sim_data or {}))
        else:
            data = SimpleNamespace(
                qpos=np.full(model.nq, np.nan), qvel=np.full(model.nv, np.nan),
            )
            for joint, entry in zip(state.joints, self._joint_entries, strict=True):
                data.qpos[entry.qpos], data.qvel[entry.dof] = joint.position, joint.velocity
        context = {
            "model": model, "data": data, "last_action": last_action,
            "parameters": parameters, "now_seconds": state.stamp,
        }
        if samples:
            context["samples"] = samples
        self._fill_bindings(state, context, simulation)
        return data

    def release_controls(self):
        if self._browser_input:
            from botlab.command_input import release_command_node

            for binding in self.bindings:
                if binding["type"] == "obs-commands":
                    release_command_node(binding["nodeId"])
            self._browser_input = False

    def _fill_bindings(self, state, context, simulation):
        """Fill every binding, each by the first reader that takes it: the page's own sample,
        then the reader prepared for it (:mod:`omo._prepared`), then botlab-python's. Which
        sample a binding can take, and which prepared reader belongs to it, is settled when
        bindings or readers change instead of looked up for every binding on every step."""
        samples = context.get("samples", {})
        bindings = self.bindings
        readers = self._readers if self.web else ()
        plan = self._plan
        if (plan is None or plan[0] is not bindings or plan[1] is not readers
                or len(plan[2]) != len(bindings)
                or not all(map(_same_object, bindings, plan[3]))):
            # A replacement or edited binding list (a reset), or readers prepared again,
            # gets a new plan.
            sources = self.subscription.sources
            count = len(readers)
            sequence = tuple(bindings)
            entries = tuple(
                (binding, sources.get(binding["nodeId"]), readers[index] if index < count else None)
                for index, binding in enumerate(sequence)
            )
            plan = self._plan = bindings, readers, entries, sequence
        data, last_action = context["data"], context["last_action"]
        for binding, source, reader in plan[2]:
            if source in samples:
                # The page has already run the reader, including user transforms.
                binding["processor"].set_data_all(samples[source])
                continue
            if reader is not None and reader(binding, data, last_action):
                continue
            kind = binding["type"]
            if not simulation and kind == "obs-mujoco-query":
                config = binding["data"]
                name = config["target"]
                fill_observation, _, transform_vector = _reader()
                with _arrays().errstate(over="ignore", invalid="ignore"):
                    vector = transform_vector(state.measurements[name], config)
                if not _arrays().isfinite(vector).all():
                    raise AdapterError(f"non-finite measured sensor.data input for {name!r}")
                binding["processor"].set_data(vector)
            elif (state.imu is not None and kind in _IMU and binding["data"].get("targetKind") != "body"
                    and binding["data"].get("gravityTargetKind") != "body"):
                imu = state.imu
                np = _arrays()
                fill_observation, projected_gravity_from_quaternion, transform_vector = _reader()
                if kind == "obs-imu":
                    vector = (*imu.orientation, *imu.angular_velocity)
                elif kind == "obs-base-ang-vel":
                    vector = imu.angular_velocity
                else:
                    # SDK root observations read a float32 quaternion before projection.
                    # Match that rounding point for measurements, retaining raw IMU precision elsewhere.
                    quat = imu.orientation if simulation else np.asarray(imu.orientation, dtype=np.float32)
                    vector = projected_gravity_from_quaternion(quat)
                binding["processor"].set_data(transform_vector(np.asarray(vector, dtype=np.float32), binding["data"]))
            else:
                _reader()[0](binding, context)
