"""Bind external observations to the embedded BotLab controller.

The runtime evaluates the same compiled plan used by local simulation.
Only the adapter advances physics.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import TYPE_CHECKING

from ._errors import AdapterError, OmoError
from .hil_subscription import simulation_fields
from .observations import Observations
from .output import BrowserOutput, OutputLayout

if TYPE_CHECKING:
    from botlab import ControllerOutput


class ProjectNotSupported(OmoError):
    """The project's controller cannot be run as an OMO command source."""


def _finite_values(values):
    return {key: float(value) for key, value in values.items()
            if isinstance(key, str) and key and len(key) <= 256
            and type(value) in (int, float) and math.isfinite(value)}


class CompiledProject:
    """A BotLab project opened for compute-only stepping.

    Needs the botlab runtime extras (numpy, mujoco, onnxruntime). The
    graph consumes normalized samples supplied by the caller.
    """

    def __init__(self, directory):
        from botlab import open_headless

        self._run = open_headless(directory)
        self._result = None
        self._step_index = 0
        self._last_action = None

    @property
    def name(self) -> str:
        return str(self._run.manifest.get("name") or "")

    @property
    def physics(self):
        """The project's ``MujocoPhysics``: the model and data the adapter wraps."""
        return self._run.physics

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
            self.output = OutputLayout(model, session._control_payload(), info)
        self.observations = Observations(model, self.output, session.observation_bindings(), web=web)
        self.observations.sim_fields.update(session.controller_fields())

    def telemetry(self) -> dict:
        """Serialize the same result as a local step. Deliver scene events once."""
        step = self._result
        if step is None:
            return {"metrics": {}, "readback": {}, "calls": 0, "inference_ms": 0.0}
        result = {
            "metrics": _finite_values(step.metrics),
            "readback": _finite_values(step.readback),
            "calls": step.calls,
            "inference_ms": step.inference_ms,
        }
        if step.scene_events and not self._events_sent:
            result["sceneEvents"] = step.scene_events
            self._events_sent = True
        if step.decisions:
            result["decisions"] = step.decisions
        if step.claimed_keys:
            result["claimedKeys"] = step.claimed_keys
        return result

    def web_subscription(self):
        """Tell the page which user inputs and simulation samples this project reads."""
        return self.observations.subscription.describe(
            self._run.session.command_plans(), self._run.manifest["parameters"],
        )

    @property
    def action(self):
        """The policy's latest action for numerical comparisons."""
        if isinstance(self._last_action, dict):
            return {key: values.copy() for key, values in self._last_action.items()}
        return None if self._last_action is None else self._last_action.copy()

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

        def fill(last_action, read_parameter):
            return self.observations.fill(state, last_action, read_parameter, simulation=simulation)

        def reset_scene(reason, spec):
            nonlocal state
            state = reset(reason, spec)
            check_parameters()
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
        step = session.compute_control(ControllerInput(
            index=self._step_index, last_action=self._last_action, fill_observations=fill,
            reset=reset_scene if reset is not None else None,
            parameters=state.parameters, commands=state.controls,
        ))
        self._step_index += 1
        self._result = step
        self._events_sent = False
        self._last_action = step.action
        return step

    def reset(self, *, reset_physics=True) -> None:
        """Reset the plan. A remote simulator owns its own physics reset."""
        if hasattr(self, "observations"):
            self.observations.release_controls()
        self._run.session.reset_for_run(reset_physics=reset_physics)
        self._result = None
        self._step_index = 0
        self._last_action = None

    def close(self) -> None:
        if hasattr(self, "observations"):
            self.observations.release_controls()
        self._run.close()
