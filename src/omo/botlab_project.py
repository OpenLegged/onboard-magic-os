"""The compute half of a compiled BotLab project, without the physics step.

``botlab.open_headless`` assembles a project's runtime, and
``LocalRuntimeSession.plan_step`` computes the plan and advances physics in
one call. OMO splits the two: the host only computes, the adapter owns
physics. This module calls the same upstream pieces in the same order, so a
project run through OMO produces the same torque sequence as the native
runner.

Upstream has no public compute-only step, so this reaches private attributes
of ``LocalRuntimeSession``. Keep every private access here.
"""

from __future__ import annotations

from dataclasses import dataclass

from ._errors import OmoError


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
    project's graph keeps reading the physics state the adapter produces.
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

    def requests_own_resets(self) -> bool:
        """True when the plan asks for a reset while running
        (``resetOnChange``)."""
        nodes = self._run.session._plan_nodes or []
        return any(
            (node.get("data") or {}).get("resetOnChange") is not None for node in nodes
        )

    def compute(self) -> ComputeResult:
        """Run the graph once against the current physics state and return
        what it wants written. Nothing moves."""
        import numpy as np

        from botlab.sdk._runtime_types import Frame

        session = self._run.session
        executor = session._executor
        if executor is None:
            raise ProjectNotSupported(
                "the project registered no controller plan; OMO runs graph projects "
                "(PolicyController), not Python Controller.step projects"
            )
        if session.completed:
            raise ProjectNotSupported("the run is completed; reset before computing again")
        dt = 1.0 / session._control_hz
        if session._active_step_limit is None and session._run_step_limit is not None:
            session._active_step_limit = session._run_step_limit(session._fill_parameters)
        index = self._step_index - session._plan_step_offset
        frame = Frame(dt, index * dt, index)
        session._current_frame = frame
        self._run.physics.fill_observations(
            executor, last_action=self._last_action, parameters=session._fill_parameters
        )
        session._in_plan_step = True
        try:
            executor.step(frame=frame)
        finally:
            session._in_plan_step = False
        if session._pending_plan_reset is not None:
            session._pending_plan_reset = None
            raise ProjectNotSupported(
                "the controller asked for a reset while running; OMO resets only between runs"
            )
        self._last_action = np.array(session._policy_action(), dtype=np.float32)
        control, pd = session._control_payload()
        self._step_index += 1
        session._completed_steps += 1
        session.completed = (
            session._active_step_limit is not None
            and session._completed_steps >= session._active_step_limit
        )
        return ComputeResult(
            frame.index, frame.time, control, pd, session.completed
        )

    def reset(self) -> None:
        """The native runner's reset preamble, physics included."""
        self._run.session.reset_for_run()
        self._step_index = 0
        self._last_action = None

    def close(self) -> None:
        self._run.close()
