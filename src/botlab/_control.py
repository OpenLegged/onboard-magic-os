"""One control period, independent of the owner of the physics clock."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Protocol

from ._compat import SLOTS

if TYPE_CHECKING:
    from numpy import ndarray

    from .sdk._runtime_types import Frame

_PD_COLUMNS = {
    "target": "target", "kps": "kps", "kds": "kds",
    "effortMin": "effort_min", "effortMax": "effort_max",
    "ctrlIndices": "ctrl_indices", "qposIndices": "qpos_indices", "qvelIndices": "qvel_indices",
}


def _vector(values):
    return values.tolist() if hasattr(values, "tolist") else list(values)


class ObservationFrame(Protocol):
    """The state arrays used by callback controllers and scoped ctrl composition."""

    qpos: Sequence[float]
    qvel: Sequence[float]
    ctrl: Sequence[float]
    actuator_force: Sequence[float]
    time: float


@dataclass(frozen=True, **SLOTS)
class ControllerInput:
    """Input to a single synchronous controller evaluation.

    The observation producer populates the session's observation bindings
    from a single snapshot, returning the raw state for callback controllers.
    It is called again after an explicit reset, never after a physics step.
    A reset handler applies the requested pose and returns the new start time.
    Parameter and raw input snapshots override persistent inputs for this call.
    """

    index: int
    fill_observations: Callable[[ndarray | dict | None, Callable], ObservationFrame | None]
    last_action: ndarray | dict | None = None
    parameters: Mapping[str, float] | None = None
    commands: Sequence[Mapping] | None = None
    reset: Callable[[str, dict | None], float | None] | None = None


@dataclass(frozen=True, **SLOTS)
class ControllerOutput:
    """Control buffers and reports for the same frame, before physics advances.

    Apply the raw control vector once if present. A substep PD buffer, when
    present, takes priority at its absolute actuator indices on each substep.
    The action is a feedback snapshot, keyed by robot for a group. Custom
    controllers have no policy action. Consume the buffers before the next call.
    """

    frame: Frame
    action: ndarray | dict | None
    control: Sequence[float] | None
    substep_pd: dict | None
    completed: bool = False
    metrics: dict = field(default_factory=dict)
    decisions: list[dict] = field(default_factory=list)
    scene_events: list[dict] = field(default_factory=list)
    calls: int = 0
    inference_ms: float = 0.0
    readback: dict = field(default_factory=dict)
    claimed_keys: list[str] = field(default_factory=list)

    def action_buffers(self) -> dict:
        """Return the JSON form of BotLab's ControllerAction, including mixed groups."""
        output = {}
        if self.control is not None:
            output["ctrl"] = _vector(self.control)
        if self.substep_pd is not None and len(self.substep_pd["target"]):
            output["substepPd"] = {
                name: _vector(self.substep_pd[key]) for name, key in _PD_COLUMNS.items()
            }
        # Passive projects still execute one frame with an empty control vector.
        return output or {"ctrl": []}
