"""Bind external observations to the embedded BotLab controller.

The runtime evaluates the same compiled plan used by local simulation.
Only the adapter advances physics.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from contextlib import ExitStack
from time import monotonic
from typing import TYPE_CHECKING

import numpy as np

from ._errors import AdapterError, ManifestError, OmoError
from .gravity_guard import load_gravity_guard, policy_gravity
from .hil_subscription import simulation_fields
from .model_cache import open_project
from .observations import Observations
from .output import BrowserOutput, OutputLayout
from .sim import limits as simulation_limits
from .sim.commands import bind_limits
from .torque_speed import runtime_with_field

if TYPE_CHECKING:
    from botlab import ControllerOutput

#: A realtime command stays executable for this many control periods. Five
#: periods cover one computation and its delivery with headroom, while a
#: command the page has not acknowledged cannot keep driving it long after.
COMMAND_TIMEOUT_PERIODS = 5


class ProjectNotSupported(OmoError):
    """The project's controller cannot be run as an OMO command source."""


def _finite_values(values):
    return {key: float(value) for key, value in values.items()
            if isinstance(key, str) and key and len(key) <= 256
            and type(value) in (int, float) and math.isfinite(value)}


_FLOAT32 = np.zeros(1, np.float32)


def _float32(value) -> float:
    """``value`` as a float32 holds it, as a Python float."""
    _FLOAT32[0] = value
    return float(_FLOAT32[0])


def _page_plays_the_scene(event) -> None:
    """The scene receiver a project registers with its botlab-python session.

    ``Simulation.emit_scene()`` needs a simulator-side scene; the page is
    that for web HIL, and it receives the events with the step's telemetry
    (``CompiledProject.telemetry``), so there is nothing to do as they come.
    """
    del event


class CompiledProject:
    """A BotLab project opened for compute-only stepping.

    Needs the botlab runtime extras (numpy, mujoco, onnxruntime). The
    graph consumes normalized samples supplied by the caller.
    """

    def __init__(self, directory):
        """Open the project for compute-only stepping."""
        from botlab._runtime import _tape
        from botlab.control_plan import BotLabError

        # The controller's hot path (the compiled loop, the model nodes' checks) is compiled
        # code; there is no NumPy path to fall back to, so this is settled before anything loads.
        if _tape.kernel() is None:
            raise OmoError(
                "the OMO controller needs Numba on this machine: install it with "
                "pip install 'botlab-python[fast]' (or pip install numba) and restart"
            )

        self._directory = directory
        self._gravity_guard = load_gravity_guard(directory)
        try:
            self._run = open_project(directory)
            self.directory = self._run.directory
        except BotLabError as exc:
            raise AdapterError(str(exc)) from exc
        from botlab._control import ControllerInput

        from .adapter.project import verify_deployment

        self._input = ControllerInput  # the step's input, made without importing again
        try:
            # A static plan exposes the original declarations for digest
            # checks. The command bindings need each resolved active config.
            self.robot_resources = tuple(
                dict(item, config=self._run.session.preset_resolution(item["id"]).config)
                for item in self._run.manifest["resources"] if item["kind"] == "robot"
            )
            try:
                verify_deployment(self._run.directory, self.robot_resources, self._run.session)
            except ManifestError as exc:
                raise AdapterError(str(exc)) from exc
            self._run.session.register_scene_event_receiver(_page_plays_the_scene)
            self.torque_speed, self.limit_pd_target_to_joint_range = simulation_limits.install(
                self.physics, directory, self.robot_resources,
            )
            self.preset_limits = bind_limits(
                self.physics, self.robot_resources, self.limit_pd_target_to_joint_range,
            )
        except BaseException:
            self._run.close()
            raise
        self._measurement_plan = ExitStack()
        self._result = None
        self._events_sent = False
        self._step_index = 0
        self.measurement_setup_ms = 0.0
        self._last_action = None
        # What a step reads without looking it up again: the period, the declared parameters
        # (their names and limits) and the callbacks ``ControllerInput`` takes.
        self._period = 1.0 / self.control_hz
        declared = self._run.manifest["parameters"]
        self._declared = declared
        self._limits = {name: tuple(limit for limit in (spec.get("min"), spec.get("max")) if limit is not None)
                        for name, spec in declared.items()}
        self._state = self._simulation = self._resetter = None
        self._deviations = 0

    @property
    def name(self) -> str:
        return str(self._run.manifest.get("name") or "")

    @property
    def robot_sources(self) -> tuple[str, ...]:
        return tuple(item["source"] for item in self.robot_resources)

    @property
    def physics(self):
        """The project's ``MujocoPhysics``: the model and data the adapter wraps."""
        return self._run.physics

    @property
    def session(self):
        """The botlab-python session that runs the controller."""
        return self._run.session

    @property
    def control_hz(self) -> int:
        return self._run.control_hz

    @property
    def physics_hz(self) -> int:
        return self._run.physics_hz

    @property
    def decimation(self) -> int:
        return self._run.session.decimation

    @property
    def completed(self) -> bool:
        return self._run.session.completed

    @property
    def state_rate_hz(self) -> int:
        """How often the page publishes states in realtime. ``state_hz`` in
        ``config/runtime.yaml`` when set, otherwise the physics rate; it must
        divide ``physics_hz`` and be an integer multiple of ``control_hz``."""
        legal = list(range(self.control_hz, self.physics_hz + 1, self.control_hz))
        legal = [hz for hz in legal if self.physics_hz % hz == 0]
        runtime = runtime_with_field(self._directory, "state_hz")
        if not runtime:
            return self.physics_hz
        value = runtime["state_hz"]
        if type(value) is not int or value not in legal:
            choices = ", ".join(str(hz) for hz in legal)
            raise AdapterError(
                f"config/runtime.yaml state_hz: {value!r} is invalid; "
                f"expected one of {choices}")
        return value

    @property
    def command_timeout_s(self) -> float:
        """How long a realtime command stays valid after its state."""
        return COMMAND_TIMEOUT_PERIODS / self.control_hz

    def snapshot_fields(self):
        """Extra arrays selected by the simulation project's own queries."""
        session = self._run.session
        return simulation_fields(session.observation_bindings()) | session.controller_fields()

    def prepare(self, info=None):
        """Choose the destination before inspecting any joint mapping."""
        session = self._run.session
        if not session.compiled_plans() and not session.has_custom_controller:
            raise ProjectNotSupported("the project did not register a controller")
        model = self.physics.model
        if info and (
            not math.isclose(info.control_period, 1 / self.control_hz, rel_tol=1e-6)
            or not math.isclose(info.timestep, model.opt.timestep, rel_tol=1e-6)
        ):
            raise AdapterError("the backend control period or physics timestep differs from the project")
        web = info is not None and info.web_hil
        if info is not None and info.offers_realtime:
            _ = self.state_rate_hz  # refuse a bad state_hz now, before a run opens
        if web:
            # Static policies can use just the project robots. A callback can read
            # scene_qpos / scene_qvel, so a shorter subscription would corrupt its view.
            if session.has_custom_controller and (
                info.dimensions["nq"] != model.nq or info.dimensions["nv"] != model.nv
            ):
                raise AdapterError("custom controllers require matching full scene dimensions")
            self.output = BrowserOutput(
                model, info, preset_limits=self.preset_limits,
                limit_pd_target_to_joint_range=self.limit_pd_target_to_joint_range,
            )
        else:
            if session.has_custom_controller:
                raise ProjectNotSupported("a joint backend requires a static controller output")
            # The first control payload's shape before any step: the layout
            # the joint backend maps.
            self.output = OutputLayout(
                model, session.control_payload(), info,
                preset_limits=self.preset_limits,
                limit_pd_target_to_joint_range=self.limit_pd_target_to_joint_range,
            )
        self.observations = Observations(model, self.output, session.observation_bindings(), web=web)
        self.observations.sim_fields.update(session.controller_fields())

    def telemetry(self) -> dict:
        """Serialize the same result as a local step. Deliver scene events once."""
        step = self._result
        if step is None:
            return {"metrics": {}, "readback": {}, "calls": 0, "inference_ms": 0.0}
        result = self.step_telemetry(step, events=not self._events_sent)
        self._events_sent = True
        return result

    @property
    def last_result(self):
        """A completed control step. Its telemetry can be encoded after dispatch."""
        return self._result

    @staticmethod
    def step_telemetry(step, *, events=True) -> dict:
        result = {
            "metrics": _finite_values(step.metrics),
            "readback": _finite_values(step.readback),
            "calls": step.calls,
            "inference_ms": step.inference_ms,
        }
        if step.scene_events and events:
            result["sceneEvents"] = step.scene_events
        if step.decisions:
            result["decisions"] = step.decisions
        if step.claimed_keys:
            result["claimedKeys"] = step.claimed_keys
        return result

    def web_subscription(self, *, realtime: bool = False):
        """Tell the page which user inputs and simulation samples this project reads."""
        session = self._run.session
        plans = [
            {"owner": plan["owner"], "nodes": [
                {
                    **node,
                    # The step writes its evaluated command vector into the
                    # binding declaration; that runtime value is not part of
                    # the page's subscription.
                    "data": {key: value for key, value in node["data"].items() if key != "values"},
                }
                for node in plan["nodes"]
            ]}
            for plan in session.command_plans()
        ]
        subscription = self.observations.subscription.describe(
            plans, self._run.manifest["parameters"],
        )
        if not realtime:
            return subscription
        subscription = dict(subscription)
        subscription["clock"] = {
            "mode": "realtime",
            "state_rate_hz": self.state_rate_hz,
            "command_timeout_s": self.command_timeout_s,
        }
        if "sensors" in subscription:
            subscription["sensors"] = [
                {**node, "rate_hz": self.control_hz} for node in subscription["sensors"]
            ]
        return subscription

    @property
    def action(self):
        """The policy's latest action for numerical comparisons."""
        if isinstance(self._last_action, dict):
            return {key: values.copy() for key, values in self._last_action.items()}
        return None if self._last_action is None else self._last_action.copy()

    def _prepare_measurements(self, state):
        """Use one telemetry selection for the recording, restored on reset."""
        from .real.measurements import unavailable_observations

        bindings = self.observations.bindings
        unavailable = unavailable_observations(bindings, state)
        if unavailable:
            plan = self._measurement_plan
            plan.callback(setattr, self.observations, "bindings", bindings)
            self.observations.bindings = plan.enter_context(self._run.session.available_metrics(unavailable))

    def compute(self, state, *, simulation: bool, parameters=None, commands=None, dt=None,
                reset=None) -> ControllerOutput:
        """Evaluate one state and the optional parameter and discrete input changes.

        Parameters persist like BotLab's sliders. Set a mapped command to
        None to release its override. The caller owns time and physics.
        """
        session = self._run.session
        if session.has_controller_group and not simulation:
            raise ProjectNotSupported("multi-robot controllers require simulation")
        if session.completed:
            raise ProjectNotSupported("the run is completed; reset before computing again")
        period = self._period
        if dt is None:
            dt = period
        if not math.isfinite(dt) or not math.isclose(dt, period, rel_tol=1e-6):
            raise ProjectNotSupported(f"the compiled graph requires a step of {period:g} s")
        run = self._run
        for name, value in (parameters or {}).items():
            run.set_parameter(name, value)
        for name, value in (commands or {}).items():
            if value is None:
                run.clear_command(name)
            else:
                run.set_command(name, value)
        # What the step's callbacks read: no closure is made per step.
        self._state, self._simulation, self._resetter = state, simulation, reset
        self._check_parameters()
        if state.controls is not None:
            self.observations.validate_controls(state.controls, simulation=simulation)
        if self._step_index == 0:
            # A rejected first sample can be retried with different inputs.
            self._measurement_plan.close()
            if not simulation and not self.observations.web:
                before = monotonic()
                self._prepare_measurements(state)
                self.measurement_setup_ms = (monotonic() - before) * 1000
        try:
            step = session.compute_control(self._input(
                index=self._step_index, last_action=self._last_action, fill_observations=self._fill,
                reset=self._reset_scene if reset is not None else None,
                parameters=self._slider_values() if state.parameters else state.parameters,
                commands=state.controls,
            ))
        except ValueError as exc:
            # Velocity PD checks its reference inside the SDK graph, before
            # reducing it to the direct torque that OMO can inspect.
            if self.preset_limits is None or "limits.velocity" not in str(exc):
                raise
            raise AdapterError(str(exc)) from exc
        guard = self._gravity_guard
        if guard:
            guard.commit(self._deviations)
        self._step_index += 1
        self._result = step
        self._events_sent = False
        self._last_action = step.action
        return step

    def _fill(self, last_action, read_parameter):
        """``ControllerInput.fill_observations``: the observations of this step's state."""
        state, simulation = self._state, self._simulation
        data = self.observations.fill(state, last_action, read_parameter, simulation=simulation)
        guard = self._gravity_guard
        if guard:
            self._deviations = guard.check(policy_gravity(self.observations, state, simulation=simulation))
        return data

    def _reset_scene(self, reason, spec):
        """``ControllerInput.reset``: the scene resets and the step goes on from the new state."""
        reset = self._resetter
        self._state = state = reset(reason, spec)
        self.output.reset()
        self._check_parameters()
        guard = self._gravity_guard
        if guard:
            guard.reset(round(state.stamp / self._period))
        return state.stamp

    def check_motion_clock(self, frames):
        clock = self._declared.get("motion_frame")
        if (not clock or clock.get("default") != 0 or clock.get("min") != 0
                or "max" not in clock or clock["max"] < frames - 1 or "options" in clock):
            raise ProjectNotSupported("motion_frame must cover every reference frame starting at zero")

    def set_start_motion(self, spec, value):
        """Bind once before the first measurement, without a scene reset."""
        param = self._declared.get("motion_id")
        if self._step_index or not param or param["default"] != spec["default"]:
            raise ProjectNotSupported("real_motion requires matching motion_id defaults before startup")
        labels = {item["value"]: item["label"] for item in param.get("options", ())}
        for item in spec["options"]:
            label = labels.get(item["value"])
            allowed = label.values() if isinstance(label, dict) else (label,)
            if item["label"] not in allowed:
                raise ProjectNotSupported("real_motion does not match the deployed motion_id options")
        self._run.set_parameter("motion_id", value)

    def _check_parameters(self):
        state, declared = self._state, self._declared
        if self.observations.web and declared and state.parameters is None:
            raise AdapterError("missing declared browser parameters")
        parameters = state.parameters
        if parameters is not None:
            if not self._simulation:
                raise AdapterError("browser parameters require a simulation state")
            if not isinstance(parameters, Mapping) or parameters.keys() != declared.keys():
                raise AdapterError("browser parameters must match the project's declarations")

    def _slider_values(self):
        """What the page sent, with a limit that float32 rounded outwards (pi/2) put back."""
        values = dict(self._state.parameters)
        for name, value in values.items():
            for limit in self._limits.get(name, ()):
                if value != limit and _float32(value) == _float32(limit):
                    values[name] = limit
        return values

    def reset(self, *, reset_physics=True) -> None:
        """Reset the plan. A remote simulator owns its own physics reset."""
        self._measurement_plan.close()
        if hasattr(self, "observations"):
            self.observations.release_controls()
            self.observations.reset()
        self._run.session.reset_for_run(reset_physics=reset_physics)
        if self._gravity_guard:
            self._gravity_guard.reset()
        self._result = None
        self._events_sent = False
        self._step_index = 0
        self.measurement_setup_ms = 0.0
        self._last_action = None
        if hasattr(self, "output") and hasattr(self.output, "reset"):
            self.output.reset()

    def close(self) -> None:
        self._measurement_plan.close()
        if hasattr(self, "observations"):
            self.observations.release_controls()
        self._run.close()
