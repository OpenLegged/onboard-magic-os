"""The MuJoCo adapter behind a bus: the simulated robot as another process
has it. This side owns the physics and never computes a command; the host on
the other side computes and never touches physics.

The bus paces it: one control period of physics per call of the period
timer, then the state is published. Over ROS 2 that is real time; over a
:class:`omo.bus.MemoryBus` the clock moves only when the host waits.
"""

from __future__ import annotations

from .. import transport
from .._errors import AdapterError
from ..botlab_project import CompiledProject
from ..bus import COMMAND, INFO, RECEIPT, RESET, STATE, Bus
from ..contract import AdapterInfo
from .mujoco_adapter import SimAdapter


class SimNode:
    def __init__(self, bus: Bus, project: CompiledProject, *, target_id: str = "sim"):
        self._bus = bus
        self._project = project
        self._adapter = SimAdapter(
            project.physics.model,
            project.physics.data,
            target_id=target_id,
            decimation=project.decimation,
        )
        self.period = project.decimation * float(project.physics.model.opt.timestep)
        if not self.period > 0:
            raise AdapterError(f"the control period is {self.period:g} s; it must be positive")
        bus.subscribe(COMMAND, self._on_command)
        bus.subscribe(RESET, self._on_reset)
        self._describe()
        bus.every(self.period, self._on_period)

    @property
    def adapter(self) -> SimAdapter:
        """The adapter, for whoever wants to look at the physics."""
        return self._adapter

    def _describe(self) -> None:
        adapter = self._adapter
        info = AdapterInfo(adapter.target_id, adapter.joints, adapter.actuation)
        self._bus.publish(INFO, transport.encode_info(info), keep=True)
        self._bus.publish(STATE, transport.encode_state(adapter.state()))

    def _on_command(self, text: str) -> None:
        receipt = self._adapter.command(transport.decode_frame(text))
        self._bus.publish(RECEIPT, transport.encode_receipt(receipt))

    def _on_reset(self, text: str) -> None:
        """Reset when the request names the generation the adapter is on. A
        request that knows the adapter only as it was is stale, and a reset
        is not something to do twice on one request."""
        if transport.decode_reset(text) != self._adapter.generation:
            return
        self._project.reset()
        self._adapter.reset()
        self._describe()

    def _on_period(self) -> None:
        self._adapter.advance()
        self._bus.publish(STATE, transport.encode_state(self._adapter.state()))
