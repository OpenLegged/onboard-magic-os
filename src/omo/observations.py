"""Bind a measured state to the graph, without stepping an engine.

The simulator owns all dynamic state, including samples taken before the
last integration. A recording of a real robot has only its declared
measurements. Check the distinction before the first inference.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from types import MappingProxyType, SimpleNamespace
from typing import TYPE_CHECKING

import numpy as np
from botlab.compat import zip

from ._errors import AdapterError
from .contract import (
    ACTIVE,
    IDLE,
    MUJOCO_CTRL,
    SIM_DATA_SHAPES,
    SIMULATION_INPUTS,
    FloatVector,
    RobotState,
)
from .hil_subscription import HilSubscription

if TYPE_CHECKING:
    pass

_IMU = {"obs-base-ang-vel", "obs-projected-gravity", "obs-imu"}
_NO_FIELDS = {}
#: What the step's path reads, resolved at the first ``Observations`` (see its ``__init__``).
_FILL_OBSERVATION = (None, None, None)
_ObservationError = ValueError


class _Fields(set):
    """``sim_fields`` with a version: the layout of the state's buffers is rebuilt when it grows."""

    version = 0

    def add(self, name):
        self.version += 1
        return super().add(name)

    def update(self, *others):
        self.version += 1
        return super().update(*others)


def _unit_quaternion(values):
    return len(values) == 4 and math.isclose(math.hypot(*values), 1.0, abs_tol=1e-4)


def _finite_coordinates(values):
    if type(values) is FloatVector:
        return bool(np.isfinite(values._array).all())
    return all(map(math.isfinite, values))


class _SimulationData:
    """Read-only view for SDK observation readers. No physics or cached samples.

    ``qpos`` / ``qvel`` are read-only views of the observation program's own float64 buffers
    (one object for as long as that program lives); ``time`` and ``fields`` are the step's."""

    __slots__ = ("qpos", "qvel", "time", "fields")

    def __init__(self, qpos, qvel, time, fields):
        self.qpos, self.qvel, self.time, self.fields = qpos, qvel, time, fields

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
        self.sim_fields = _Fields(self.subscription.fields)
        self.subscription.fields = self.sim_fields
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
        self._measurement_bindings = None
        # The state-fed bindings run as one compiled program (botlab ``_observe``); its entry
        # checks are validate's coordinate and quaternion checks. OMO's controller requires
        # Numba (CompiledProject refuses to open without it).
        from botlab._runtime._checks import nonfinite
        from botlab._runtime._observe import ObservationError, ObservationRunner
        from botlab.observations import fill_observation as fill
        from botlab.observations import projected_gravity_from_quaternion, transform_vector

        # Resolved here, once: nothing is imported on the step's path.
        global _FILL_OBSERVATION, _ObservationError
        _FILL_OBSERVATION = (fill, projected_gravity_from_quaternion, transform_vector)
        _ObservationError = ObservationError
        self._runner = ObservationRunner(model, quaternions=tuple(self._quaternions))
        self._check64 = nonfinite(np.float64)
        self._nq, self._nv = model.nq, model.nv
        self._sim_layouts, self._sim_layouts_version, self._sim_last = {}, -1, None
        self._data = self._data_program = None
        self._fields_source, self._fields = None, MappingProxyType({})
        self._skip_key = self._compiled = None
        if not web:
            self._joint_names = tuple(layout.actuation)
            self._joint_entries = tuple(layout.actuation.values())

    def reset(self):
        """Build the program again: the state and the bindings start over."""
        self._runner.reset()
        self._skip_key = self._compiled = None

    def validate_controls(self, controls, *, simulation):
        if not simulation:
            raise AdapterError("browser controls require a simulation state")
        from botlab.display import parse_input_snapshot

        try:
            parse_input_snapshot(controls)
        except (ValueError, OverflowError) as error:
            raise AdapterError(f"invalid simulation controls: {error}") from error
        self._browser_input = True

    def validate(self, state: RobotState, *, simulation: bool, coordinates: bool = True) -> dict:
        """Check a state. ``coordinates`` off leaves qpos / qvel and the quaternions to the
        compiled program, which checks them in the same call that reads them."""
        if simulation and state.measurements is not None:
            raise AdapterError("hardware measurements require a measured state")
        if not simulation and (self.web or state.sensors is not None or state.parameters is not None):
            raise AdapterError("browser observations require a simulation state")
        samples = self.subscription.read(state.sensors)
        generation, sequence, session = state.generation, state.sequence, state.session
        if (not isinstance(state.target_id, str) or not state.target_id
                or type(generation) is not int or generation < 0
                or type(sequence) is not int or sequence < 0
                or (session is not None and (not isinstance(session, str) or not session))):
            raise AdapterError("invalid target, generation, sequence or session")
        stamp = state.stamp
        if not math.isfinite(stamp) or stamp < 0:
            raise AdapterError("state timestamp must be finite and non-negative")
        inputs = state.inputs
        valid = None
        if inputs is not SIMULATION_INPUTS:  # the one input a page sends: nothing to look at per item
            valid = {item.name: item.valid for item in inputs}
            required_input = "simulation" if self.web else "joint_state"
            if len(valid) != len(inputs) or not valid.get(required_input):
                raise AdapterError(f"state must include one valid {required_input} input")
            for item in inputs:
                if not item.valid:
                    raise AdapterError(f"input {item.name!r} is not valid")
        if self.web and (state.joints or state.imu is not None):
            raise AdapterError("browser samples carry simulation buffers only")
        if simulation:
            qpos, qvel = state.qpos, state.qvel
            if qpos is None or qvel is None or len(qpos) != self._nq or len(qvel) != self._nv:
                raise AdapterError(
                    f"simulation requires full qpos[{self._nq}] and qvel[{self._nv}]"
                    " including floating base and passive joints"
                )
            if coordinates and (not _finite_coordinates(qpos) or not _finite_coordinates(qvel)):
                raise AdapterError("non-finite simulation coordinates")
            self._check_sim_data(state.sim_data)
            if coordinates and any(
                    not _unit_quaternion(state.qpos[i:i + 4]) for i in self._quaternions):
                raise AdapterError("invalid floating base or ball-joint quaternion")
        if not self.web:
            self._validate_joint_sample(state, valid, simulation)
        return samples

    def _check_sim_data(self, fields):
        """The state's dynamic buffers, checked as they come.

        A layout (which field goes where in one float64 buffer, and which fields are present
        but not read by the project) is settled once per set of field names; a step then copies
        each field into its place and checks the whole buffer in one call. A missing field, an
        unknown one, a wrong length or a non-finite value fails that step."""
        if type(fields) is not dict and not isinstance(fields, Mapping):
            if fields is not None:
                raise AdapterError("sim_data must be a mapping")
            fields = _NO_FIELDS
        keys = fields.keys()
        last = self._sim_last
        if last is not None and last[2] == self.sim_fields.version and keys == last[0]:
            layout = last[1]  # the usual case: the same fields as last step
        else:
            layout = None
            if self._sim_layouts_version == self.sim_fields.version:
                layout = self._sim_layouts.get(frozenset(keys))
            if layout is None:
                layout = self._settle_sim_data(keys)
            self._sim_last = (frozenset(keys), layout, self.sim_fields.version)
        buffer, columns, extras = layout
        for name, place, size, _start in columns:
            values = fields[name]
            # The length is compared here: the copy would spread a single value over the place.
            # A FloatVector is copied in C: nothing of it is boxed on the way.
            if type(values) not in (tuple, FloatVector) or len(values) != size:
                raise AdapterError(f"simulation requires finite sim_data.{name}[{size}]")
            try:
                place[:] = values._array if type(values) is FloatVector else values
            except (TypeError, ValueError):
                raise AdapterError(f"simulation requires finite sim_data.{name}[{size}]") from None
        bad = self._check64(buffer)
        if bad >= 0:
            for name, _place, size, start in columns:
                if bad < start + size:
                    raise AdapterError(f"simulation requires finite sim_data.{name}[{size}]")
        for name, size in extras:  # present but not read: checked as it comes
            values = fields[name]
            if type(values) not in (tuple, FloatVector) or len(values) != size or not _finite_coordinates(values):
                raise AdapterError(f"simulation requires finite sim_data.{name}[{size}]")

    def _settle_sim_data(self, keys):
        """The layout for one set of ``sim_data`` names, remembered by it."""
        version, names = self.sim_fields.version, frozenset(self.sim_fields)
        if not self._sim_layouts or self._sim_layouts_version != version:
            self._sim_layouts, self._sim_layouts_version, self._sim_last = {}, version, None
        if missing := names - keys:
            raise AdapterError("missing simulation fields: " + ", ".join(f"sim_data.{k}" for k in sorted(missing)))
        for name in keys:
            if name not in SIM_DATA_SHAPES:
                raise AdapterError(f"unknown simulation field sim_data.{name}")
        columns, offset = [], 0
        for name in sorted(names):
            dimension, width = SIM_DATA_SHAPES[name]
            columns.append((name, offset, getattr(self.model, dimension) * width))
            offset += columns[-1][2]
        buffer = np.zeros(offset, np.float64)
        layout = (buffer, tuple((name, buffer[at:at + size], size, at) for name, at, size in columns),
                  tuple((name, getattr(self.model, SIM_DATA_SHAPES[name][0]) * SIM_DATA_SHAPES[name][1])
                        for name in keys - names))
        self._sim_layouts[frozenset(keys)] = layout
        return layout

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
        samples = self.validate(state, simulation=simulation, coordinates=False)
        if state.status not in (IDLE, ACTIVE):
            raise AdapterError(f"cannot compute from a {state.status} state")
        program, pending = self._program(simulation)
        data = self._frame(state, program, simulation)
        context = {
            "model": self.model, "data": data, "last_action": last_action,
            "parameters": parameters, "now_seconds": state.stamp,
        }
        if samples:
            context["samples"] = samples
        self._fill_bindings(state, context, simulation, program, pending)
        return data

    def _frame(self, state, program, simulation):
        """What the SDK readers see of this state: for a simulation, read-only views of the
        observation program's own float64 buffers, filled here once from the wire's tuples; for
        a measured state, NaN outside the sampled joints, as before."""
        if not simulation:
            model = self.model
            data = SimpleNamespace(
                qpos=np.full(model.nq, np.nan), qvel=np.full(model.nv, np.nan),
            )
            for joint, entry in zip(state.joints, self._joint_entries, strict=True):
                data.qpos[entry.qpos], data.qvel[entry.dof] = joint.position, joint.velocity
            return data
        np.copyto(program.qpos, state.qpos._array if type(state.qpos) is FloatVector else state.qpos)
        np.copyto(program.qvel, state.qvel._array if type(state.qvel) is FloatVector else state.qvel)
        data = self._data
        if self._data_program is not program:
            qpos, qvel = program.qpos.view(), program.qvel.view()
            qpos.flags.writeable = qvel.flags.writeable = False  # the snapshot stays read-only
            self._data = data = _SimulationData(qpos, qvel, 0.0, MappingProxyType({}))
            self._data_program, self._fields_source = program, None
        data.time = state.stamp
        sim_data = state.sim_data
        if sim_data is not self._fields_source:
            self._fields = MappingProxyType(sim_data or {})
            self._fields_source = sim_data
        data.fields = self._fields
        return data

    def release_controls(self):
        if self._browser_input:
            from botlab.command_input import release_command_node

            for binding in self.bindings:
                if binding["type"] == "obs-commands":
                    release_command_node(binding["nodeId"])
            self._browser_input = False

    def _skipped(self, simulation):
        """The bindings another path fills: the page's subscription, and on a measured state the
        sensor query and the IMU-typed nodes (the measured IMU sample is read in Python)."""
        sources = self.subscription.sources
        return [
            index for index, binding in enumerate(self.bindings)
            if binding["nodeId"] in sources
            or (not simulation and binding["type"] in ("obs-mujoco-query", *_IMU))
        ]

    def _program(self, simulation):
        """The compiled program and the bindings it leaves to this class, in their order."""
        key = self._skip_key
        if key is None or key[0] is not self.bindings or key[1] != simulation:
            self._skip_key = key = (self.bindings, simulation, frozenset(self._skipped(simulation)))
        program = self._runner.program(self.bindings, key[2])
        cached = self._compiled
        if cached is None or cached[0] is not program:
            self._compiled = cached = (program, tuple(
                index for index in range(len(self.bindings)) if index not in program.written))
        return program, cached[1]

    def _fill_bindings(self, state, context, simulation, program, pending):
        samples = context.get("samples", {})
        fill_observation, projected_gravity_from_quaternion, transform_vector = _FILL_OBSERVATION
        last_action = context.get("last_action")
        if not self._runner.usable(program, last_action):
            # Every binding by fill_observation, which hands the processors other buffers: the
            # loop copies them itself again, and the program is built anew at the next step.
            program.release()
            pending = tuple(index for index in range(len(self.bindings)) if index not in program.skip)
        else:
            try:
                program.run(context["data"].qpos, context["data"].qvel,
                            last_action if program.has_actions else None, simulation,
                            context.get("parameters"))
            except _ObservationError as error:
                raise AdapterError(str(error)) from None
            # A command node the program left to fill_observation this step (an injected
            # vector, the page's touch buttons): in its place among the others.
            if program.skipped:
                pending = tuple(sorted((*pending, *program.skipped)))
        for index in pending:
            binding = self.bindings[index]
            source = self.subscription.sources.get(binding["nodeId"])
            if source in samples:
                # The page has already run the reader, including user transforms.
                binding["processor"].set_data_all(samples[source])
                continue
            kind = binding["type"]
            if not simulation and kind == "obs-mujoco-query":
                config = binding["data"]
                name = config["target"]
                with np.errstate(over="ignore", invalid="ignore"):
                    vector = transform_vector(state.measurements[name], config)
                if not np.isfinite(vector).all():
                    raise AdapterError(f"non-finite measured sensor.data input for {name!r}")
                binding["processor"].set_data(vector)
            elif (state.imu is not None and kind in _IMU and binding["data"].get("targetKind") != "body"
                    and binding["data"].get("gravityTargetKind") != "body"):
                imu = state.imu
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
                fill_observation(binding, context)
        if program.skipped:
            program.readopt()
