"""Run the same compiled graph on recorded measurements, with no bus or sender."""

from __future__ import annotations

import secrets

from ._errors import AdapterError
from .botlab_project import CompiledProject
from .contract import ACTIVE, IDLE, MODES, MUJOCO_CTRL, CommandFrame, Gate, RobotState, check_frame


class ReplayController:
    """One recording per reset. Simulation recordings include complete coordinates."""

    def __init__(self, directory):
        self.project = CompiledProject(directory)
        try:
            self.project.prepare()
            self.control_hz = self.project.control_hz
            self.reset()
        except BaseException:
            self.close()
            raise

    def reset(self) -> None:
        self.project.reset()
        self._last: RobotState | None = None
        self._session = secrets.token_hex(8)
        self._sequence = 0

    def compute(self, state: RobotState, *, parameters=None, commands=None, dt=None) -> CommandFrame:
        previous = self._last
        if previous is not None:
            binding = (previous.status == IDLE and previous.session is None
                       and state.status == ACTIVE and state.session is not None)
            if ((state.target_id, state.generation) != (previous.target_id, previous.generation)
                    or (state.session != previous.session and not binding)):
                raise AdapterError("recording changed target, generation or session: reset required")
            if state.sequence <= previous.sequence or state.stamp <= previous.stamp:
                raise AdapterError("recording contains a duplicate or stale state")
            if (state.qpos is None) != (previous.qpos is None):
                raise AdapterError("recording changed its source of coordinates")
        if (state.qpos is None) != (state.qvel is None):
            raise AdapterError("recording must provide qpos and qvel together")
        result = self.project.compute(
            state, simulation=state.qpos is not None, parameters=parameters, commands=commands, dt=dt,
        )
        layout = self.project.output
        frame = layout.frame(
            state, result, session=self._session, sequence=self._sequence + 1,
            validity_s=2 / self.control_hz,
        )
        modes = (MUJOCO_CTRL,) if state.qpos is not None and layout.mode == MUJOCO_CTRL else MODES
        problem = check_frame(
            frame, Gate(state.target_id, state.generation, modes, layout.limits), now=state.stamp
        )
        if problem:
            raise AdapterError(problem)
        self._sequence += 1
        self._last = state
        return frame

    def close(self):
        self.project.close()

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()
