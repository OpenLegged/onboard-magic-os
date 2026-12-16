"""Bind external observations to the embedded BotLab controller.

The runtime evaluates the same compiled plan used by local simulation.
Only the adapter advances physics.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from contextlib import ExitStack
from typing import TYPE_CHECKING

from ._errors import AdapterError, OmoError
from ._kernel import check as check_kernel
from ._kernel import install as install_kernel
from ._kernel import required as kernel_required
from .gravity_guard import load_gravity_guard, policy_gravity
from .hil_subscription import simulation_fields
from .observations import Observations
from .output import BrowserOutput, OutputLayout
from .sim import limits as simulation_limits

if TYPE_CHECKING:
    from botlab import ControllerOutput


class ProjectNotSupported(OmoError):
    """The project's controller cannot be run as an OMO command source."""


def _finite_values(values):
    return {key: float(value) for key, value in values.items()
            if isinstance(key, str) and key and len(key) <= 256
            and type(value) in (int, float) and math.isfinite(value)}


def _page_plays_the_scene(event) -> None:
    """The scene receiver a project registers with its botlab-python session.

    ``Simulation.emit_scene()`` needs a simulator-side scene; the page is
    that for web HIL, and it receives the events with the step's telemetry
    (``CompiledProject.telemetry``), so there is nothing to do as they come.
    """
    del event


def _scoped_node_id(owner, node_id):
    """Qualify a group controller's node id with its robot, as BotLab's
    browser bridge does: controllers compile independently, so their node ids
    are unique only inside one plan."""
    if owner is None:
        return node_id
    return str(owner).replace("%", "%25").replace(":", "%3A") + ":" + node_id


def _scope_group_bindings(session) -> None:
    """Scope a controller group's observation bindings and command nodes.

    botlab-python compiles each sub-plan with its robot's qpos/qvel scope but
    keeps the plan-local node ids; OMO's web protocol, readback and command
    input key per-node state, so every group binding carries its owner's
    qualified id here, once, before any step runs.
    """
    if not session.has_controller_group:
        return
    command_ids = []
    for plan in session.compiled_plans():
        owner = plan["robot_id"]
        for binding in plan["executor"].observation_bindings:
            data = dict(binding["data"])
            reference = data.get("robot")
            target = owner if not isinstance(reference, str) or reference in ("", "auto") else reference
            data["robot"] = target
            binding["data"] = data
            binding["nodeId"] = _scoped_node_id(owner, binding["nodeId"])
            if binding["type"] == "obs-commands":
                command_ids.append(binding["nodeId"])
    if command_ids:
        # Private: the session keeps the ids its command readback queries.
        session._command_node_ids = tuple(dict.fromkeys(command_ids))


class CompiledProject:
    """A BotLab project opened for compute-only stepping.

    Needs the botlab runtime extras (numpy, mujoco, onnxruntime). The
    graph consumes normalized samples supplied by the caller.
    """

    def __init__(self, directory, *, require_native=None):
        """Open the project for compute-only stepping.

        ``require_native`` fails the open unless the C++ kernel runs every
        control plan; ``None`` takes it from ``OMO_REQUIRE_NATIVE_KERNEL``.
        """
        from botlab import open_headless

        # Plans are described for the kernel as they compile: it is attached first.
        install_kernel()
        self._gravity_guard = load_gravity_guard(directory)
        self._run = open_headless(directory)
        try:
            self._run.session.register_scene_event_receiver(_page_plays_the_scene)
            _scope_group_bindings(self._run.session)
            # The preset checks and the torque-speed limiter are OMO's, not the
            # adapter's: they go on the physics botlab-python built.
            self.torque_speed, self.limit_pd_target_to_joint_range = simulation_limits.install(
                self.physics, directory, self.robot_resources,
            )
            self.kernel = check_kernel(
                self._run.session,
                require_native=kernel_required() if require_native is None else require_native,
            )
        except BaseException:
            self._run.close()
            raise
        self._measurement_plan = ExitStack()
        self._result = None
        self._step_index = 0
        self._last_action = None

    @property
    def name(self) -> str:
        return str(self._run.manifest.get("name") or "")

    @property
    def robot_sources(self) -> tuple[str, ...]:
        return tuple(item["source"] for item in self.robot_resources)

    @property
    def robot_resources(self) -> tuple[dict, ...]:
        return tuple(item for item in self._run.manifest["resources"] if item["kind"] == "robot")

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
        if web:
            self.output = BrowserOutput(model, info)
        else:
            if session.has_custom_controller:
                raise ProjectNotSupported("a joint backend requires a static controller output")
            # The first control payload's shape before any step: the layout
            # the joint backend maps. botlab-python has no public name for it.
            self.output = OutputLayout(model, session._control_payload(), info)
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

    def web_subscription(self):
        """Tell the page which user inputs and simulation samples this project reads."""
        session = self._run.session
        plans = [
            {"owner": plan["owner"], "nodes": [
                {
                    **node,
                    "id": _scoped_node_id(plan["owner"], node["id"]),
                    # The step writes its evaluated command vector into the
                    # binding declaration; that runtime value is not part of
                    # the page's subscription.
                    "data": {key: value for key, value in node["data"].items() if key != "values"},
                }
                for node in plan["nodes"]
            ]}
            for plan in session.command_plans()
        ]
        return self.observations.subscription.describe(
            plans, self._run.manifest["parameters"],
        )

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
        from botlab import ControllerInput

        session = self._run.session
        if session.has_controller_group and not simulation:
            raise ProjectNotSupported("multi-robot controllers require simulation")
        if session.completed:
            raise ProjectNotSupported("the run is completed; reset before computing again")
        period = 1.0 / self.control_hz
        if dt is None:
            dt = period
        if not math.isfinite(dt) or not math.isclose(dt, period, rel_tol=1e-6):
            raise ProjectNotSupported(f"the compiled graph requires a step of {period:g} s")
        for name, value in (parameters or {}).items():
            self._run.set_parameter(name, value)
        for name, value in (commands or {}).items():
            if value is None:
                self._run.clear_command(name)
            else:
                self._run.set_command(name, value)

        guard = self._gravity_guard
        deviations = 0

        def fill(last_action, read_parameter):
            nonlocal deviations
            data = self.observations.fill(state, last_action, read_parameter, simulation=simulation)
            if guard:
                deviations = guard.check(policy_gravity(self.observations, state, simulation=simulation))
            return data

        def reset_scene(reason, spec):
            nonlocal state
            state = reset(reason, spec)
            check_parameters()
            if guard:
                guard.reset(round(state.stamp / period))
            return state.stamp

        def check_parameters():
            declared = self._run.manifest["parameters"]
            if self.observations.web and declared and state.parameters is None:
                raise AdapterError("missing declared browser parameters")
            if state.parameters is not None:
                if not simulation:
                    raise AdapterError("browser parameters require a simulation state")
                if not isinstance(state.parameters, Mapping) or state.parameters.keys() != declared.keys():
                    raise AdapterError("browser parameters must match the project's declarations")

        check_parameters()
        if state.controls is not None:
            self.observations.validate_controls(state.controls, simulation=simulation)
        if self._step_index == 0:
            # A rejected first sample can be retried with different inputs.
            self._measurement_plan.close()
            if not simulation and not self.observations.web:
                self._prepare_measurements(state)
        step = session.compute_control(ControllerInput(
            index=self._step_index, last_action=self._last_action, fill_observations=fill,
            reset=reset_scene if reset is not None else None,
            parameters=state.parameters, commands=state.controls,
        ))
        if guard:
            guard.commit(deviations)
        self._step_index += 1
        self._result = step
        self._events_sent = False
        self._last_action = step.action
        return step

    def reset(self, *, reset_physics=True) -> None:
        """Reset the plan. A remote simulator owns its own physics reset."""
        self._measurement_plan.close()
        if hasattr(self, "observations"):
            self.observations.release_controls()
        self._run.session.reset_for_run(reset_physics=reset_physics)
        if self._gravity_guard:
            self._gravity_guard.reset()
        self._result = None
        self._step_index = 0
        self._last_action = None

    def close(self) -> None:
        self._measurement_plan.close()
        if hasattr(self, "observations"):
            self.observations.release_controls()
        self._run.close()
