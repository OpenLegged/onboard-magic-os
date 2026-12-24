"""The MuJoCo adapter behind a bus: the simulated robot as another process
has it. This side owns the physics and never computes a command; the host on
the other side computes and never touches physics.

The period timer paces it: one control period of physics per call, then the
state is published. Over ROS 2 and over a wire that is real time; over a
:class:`omo.bus.MemoryBus` the clock moves only when the host waits. Or the
host's frames do (``pace=FRAME``): lockstep, the same run whatever the
clocks are like.
"""

from __future__ import annotations

import dataclasses

from .. import transport
from .._errors import AdapterError
from ..botlab_project import CompiledProject
from ..bus import COMMAND, INFO, RECEIPT, RESET, STATE, Bus
from ..contract import CONTROL, PROTOCOL, AdapterInfo, CommandFrame
from .mujoco_adapter import SimAdapter

#: What runs the next control period. ``PERIOD``: the period timer, as a
#: device has it. ``FRAME``: every control frame taken runs one period, and
#: nothing moves between two frames.
PERIOD = "period"
FRAME = "frame"


class SimNode:
    """The simulated robot as the other end of a bus has it.

    A generation — from the start and from every reset — does not move until
    the host's first control frame of it was taken: until then the period
    timer publishes the state and nothing else. So a run over a wire begins
    as the lockstep run does, from the reset state under the first frame,
    whatever phase the timer is in and however long the wire takes. Without
    this the timer, which a reset does not re-phase, ran one uncontrolled
    period before the first frame whenever that frame was slower than its
    next tick — and on a slow wire it saw that frame expire outright (a real
    board, 2026-12-11: 2 of 27 runs refused at their first tick, 9 of 12
    ending 1.2e-4 off the native result). A device cannot wait like this;
    its adapter's own expiry is what stands between a silent host and the
    motors.

    ``pace`` is what runs the next control period. The period timer, by
    default. With ``FRAME`` every control frame taken runs one period and
    nothing moves between two frames: lockstep, so a run over a real
    transport is step for step the run in one process, however loaded the
    machine and however slow the wire. The timer still publishes the state
    once a period, so a host that joins late finds a live adapter. Lockstep
    is for a simulated robot — a device's motors do not wait for the next
    frame.
    """

    def __init__(
        self, bus: Bus, project: CompiledProject, *, target_id: str = "sim", pace: str = PERIOD
    ):
        if pace not in (PERIOD, FRAME):
            raise AdapterError(f"pace must be {PERIOD!r} or {FRAME!r}, not {pace!r}")
        self._paced_by_frame = pace == FRAME
        self._bus = bus
        self._project = project
        self._fields = project.snapshot_fields()
        self._adapter = SimAdapter(
            project.physics.model,
            project.physics.data,
            target_id=target_id,
            decimation=project.decimation,
            torque_speed=project.torque_speed,
            preset_limits=project.preset_limits,
            limit_pd_target_to_joint_range=project.limit_pd_target_to_joint_range,
        )
        self.period = project.decimation * float(project.physics.model.opt.timestep)
        if not self.period > 0:
            raise AdapterError(f"the control period is {self.period:g} s; it must be positive")
        bus.subscribe(COMMAND, self._on_command)
        bus.subscribe(RESET, self._on_reset)
        self._waiting = True  # for the first control frame of this generation
        self._describe()
        bus.every(self.period, self._on_period)

    @property
    def adapter(self) -> SimAdapter:
        """The adapter, for whoever wants to look at the physics."""
        return self._adapter

    def _describe(self) -> None:
        adapter = self._adapter
        info = AdapterInfo(
            adapter.target_id, adapter.joints, adapter.actuation,
            PROTOCOL, self.period, adapter.timestep, adapter.modes, adapter.limits,
        )
        self._bus.publish(INFO, transport.encode_info(info), keep=True)
        self._publish_state()

    def _publish_state(self) -> None:
        self._bus.publish(STATE, transport.encode_state(self._adapter.snapshot(fields=self._fields)))

    def _on_command(self, text: str) -> None:
        frame = transport.decode_frame(text)
        receipt = self._adapter.command(frame)
        if isinstance(frame, CommandFrame):
            receipt = dataclasses.replace(
                receipt, target_id=frame.target_id, generation=frame.generation,
                session=frame.session, kind=frame.kind,
            )
        if receipt.accepted and frame.kind == CONTROL:
            self._waiting = False
            if self._paced_by_frame:
                # Its state goes out before the receipt: a state newer than
                # the receipt is a verdict on the frame.
                self._run_period()
        self._bus.publish(RECEIPT, transport.encode_receipt(receipt))

    def _on_reset(self, text: str) -> None:
        """Reset when the request names the generation the adapter is on. A
        request that knows the adapter only as it was is stale, and a reset
        is not something to do twice on one request."""
        if transport.decode_reset(text) != self._adapter.generation:
            return
        self._project.reset()
        self._adapter.reset()
        self._waiting = True
        self._describe()

    def _on_period(self) -> None:
        if self._waiting or self._paced_by_frame:
            self._publish_state()
            return
        self._run_period()

    def _run_period(self) -> None:
        """One control period of physics, then its state — whether or not the
        generation is still waiting."""
        self._adapter.advance()
        self._publish_state()
