"""Bind external observations to the embedded BotLab controller.

The runtime evaluates the same compiled plan used by local simulation.
Only the adapter advances physics.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ._errors import AdapterError, OmoError
from .observations import Observations, simulation_fields
from .output import OutputLayout


class ProjectNotSupported(OmoError):
    """The project's controller cannot be run as an OMO command source."""


@dataclass(frozen=True)
class ComputeResult:
    """One control step's output, before any physics advanced.

    ``pd`` is the plan's position PD buffers with absolute model indices;
    ``control`` is a raw actuator vector, one value per actuator of the
    model. A plan produces one of the two.
    """

    index: int
    time: float
    control: list | None
    pd: dict | None
    completed: bool


class CompiledProject:
    """A BotLab project opened for compute-only stepping.

    Needs the botlab runtime extras (numpy, mujoco, onnxruntime). The
    graph consumes normalized samples supplied by the caller.
    """

    def __init__(self, directory):
        from botlab import open_headless

        self._run = open_headless(directory)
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
        return self._run.session._control_hz

    @property
    def physics_hz(self) -> int:
        return self._run.session._physics_hz

    @property
    def decimation(self) -> int:
        return self._run.session.decimation

    @property
    def completed(self) -> bool:
        return self._run.session.completed

    def has_plan(self) -> bool:
        """False for a project driven from Python (``Controller.step``),
        which registers no compiled plan."""
        return self._run.session._executor is not None

    def snapshot_fields(self):
        """Extra arrays selected by the simulation project's own queries."""
        executor = self._run.session._executor
        return simulation_fields(executor.observation_bindings) if executor is not None else set()

    def requests_own_resets(self) -> bool:
        """True when the plan asks for a reset while running
        (``resetOnChange``)."""
        nodes = self._run.session._plan_nodes or []
        return any(
            (node.get("data") or {}).get("resetOnChange") is not None for node in nodes
        )

    def prepare(self, info=None):
        """Validate static project/backend compatibility before reset or output."""
        session = self._run.session
        if not self.has_plan():
            raise ProjectNotSupported(
                "the project registered no controller plan; OMO runs graph projects "
                "(PolicyController), not Python Controller.step projects"
            )
        if session._modifier is not None:
            raise ProjectNotSupported("OMO cannot run a Python action callback")
        if self.requests_own_resets():
            raise ProjectNotSupported("the plan asks for its own resets (resetOnChange); OMO resets only between runs")
        model = self.physics.model
        if info and (
            not math.isclose(info.control_period, 1 / self.control_hz, rel_tol=1e-6)
            or not math.isclose(info.timestep, model.opt.timestep, rel_tol=1e-6)
        ):
            raise AdapterError("the backend control period or physics timestep differs from the project")
        self.output = OutputLayout(model, session._control_payload(), info)
        self.observations = Observations(model, self.output, session._executor.observation_bindings)

    def web_subscription(self):
        """Tell the page which user inputs and simulation samples this project reads."""
        return {"plans": self._run.session.command_plans(), "fields": sorted(self.observations.sim_fields)}

    @property
    def action(self):
        """The policy's latest action for numerical comparisons."""
        return None if self._last_action is None else self._last_action.copy()

    def compute(self, state, *, simulation: bool, parameters=None, commands=None, dt=None) -> ComputeResult:
        """Evaluate one state and the optional parameter and discrete input changes.

        Parameters persist like BotLab's sliders. Set a mapped command to
        None to release its override. The caller owns time and physics.
        """
        session = self._run.session
        if not self.has_plan():
            raise ProjectNotSupported(
                "the project registered no controller plan; OMO runs graph projects "
                "(PolicyController), not Python Controller.step projects"
            )
        if session.completed:
            raise ProjectNotSupported("the run is completed; reset before computing again")
        period = 1.0 / session._control_hz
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
            self.observations.fill(state, last_action, read_parameter, simulation=simulation)

        frame, self._last_action, control, pd = session.compute_plan(
            self._step_index, self._last_action, fill_observations=fill,
        )
        self._step_index += 1
        session.complete_plan_step()
        return ComputeResult(frame.index, frame.time, control, pd, session.completed)

    def reset(self, *, reset_physics=True) -> None:
        """Reset the plan. A remote simulator owns its own physics reset."""
        if hasattr(self, "observations"):
            self.observations.release_controls()
        self._run.session.reset_for_run(reset_physics=reset_physics)
        self._step_index = 0
        self._last_action = None

    def close(self) -> None:
        if hasattr(self, "observations"):
            self.observations.release_controls()
        self._run.close()
