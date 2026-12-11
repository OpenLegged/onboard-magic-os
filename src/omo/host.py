"""Control host skeleton: BotLab project -> control graph -> typed command -> adapter.

The host never writes an actuator. One control step reads the adapter's
state, runs the project's graph against the simulated physics state, turns
the graph's output into one :class:`CommandFrame`, hands it to the adapter
and lets the adapter advance physics. With the default adapter, host and
adapter share a process and the MuJoCo state; with a remote adapter the
same calls cross a bus and the project's physics only mirrors the state the
adapter reports.

Lifecycle: the host opens in standby, or in ``not_ready`` when the project
cannot be a command source. ``start`` issues a session, ``tick`` runs one
control period, ``stop`` sends a stop frame and releases the adapter. A
refused command, an invalid input, an adapter stop or a controller exception
sends a stop frame and turns the host to fault; ``recover`` and ``reset``
bring it back to standby. Nothing recovers by itself.
"""

from __future__ import annotations

import math
import secrets
from dataclasses import dataclass

from ._errors import HostError
from .botlab_project import CompiledProject, ComputeResult, ProjectNotSupported
from .contract import (
    ACTIVE,
    CONTROL,
    EFFORT,
    IDLE,
    POSITION_PD,
    STOP,
    CommandFrame,
    Effort,
    PeriodReport,
    PositionPd,
    Receipt,
    RobotState,
)
from .sim import SimAdapter
from .timings import TimingReport, Timings

DISCONNECTED = "disconnected"
NOT_READY = "not_ready"
STANDBY = "standby"
RUNNING = "running"
STOPPING = "stopping"
FAULT = "fault"


@dataclass(frozen=True)
class TickReport:
    """One control step. ``ended`` says why the run ended on this step —
    with a stop frame already sent — when it did."""

    step: int
    stamp: float
    sequence: int | None
    receipt: Receipt | None
    period: PeriodReport | None
    ended: str | None


@dataclass(frozen=True)
class RunSummary:
    seconds: float
    steps: int
    accepted: int
    rejected: int
    state: str
    reason: str | None
    joints: dict[str, float]
    #: What the run cost on the host's own clock, step by step; ``None`` when no step began.
    timings: TimingReport | None = None


class ControlHost:
    """Drive one BotLab project through one adapter.

    ``adapter`` defaults to a :class:`SimAdapter` on the project's own MuJoCo
    state. An adapter in another process offers the same calls
    (:class:`omo.remote.RemoteAdapter`) and reports ``remote``: the project's
    physics is then a mirror of the state it sends. ``validity_s`` is how
    long a command stays executable after the state it was computed from;
    two control periods by default.
    """

    def __init__(
        self,
        project,
        *,
        adapter=None,
        target_id: str = "sim",
        validity_s: float | None = None,
        controller: str = "omo",
        task: str = "run",
    ):
        self._project = CompiledProject(project)
        try:
            if validity_s is None:
                validity_s = 2.0 / self._project.control_hz
            self._validity = float(validity_s)
            if not self._validity > 0:
                raise HostError(f"validity_s must be positive, not {validity_s!r}")
            self._controller = controller
            self._task = task
            self.adapter = (
                adapter
                if adapter is not None
                else SimAdapter(
                    self._project.physics.model,
                    self._project.physics.data,
                    target_id=target_id,
                    decimation=self._project.decimation,
                )
            )
            self._reason = self._readiness()
            self._state = NOT_READY if self._reason else STANDBY
            self._session: str | None = None
            self._sequence = 0
            self.steps = 0
            self.accepted = 0
            self.rejected = 0
            self._began: float | None = None  # the adapter's clock when the run began
            self._timings: Timings | None = None  # the run's, on this host's clock
            if self._state == STANDBY:
                self._reset_all()
        except BaseException:
            self._project.close()
            raise

    # -- what the host is ---------------------------------------------------

    @property
    def state(self) -> str:
        return self._state

    @property
    def reason(self) -> str | None:
        """Why the host is not ready or faulted, when it is."""
        return self._reason

    @property
    def project(self) -> CompiledProject:
        return self._project

    @property
    def session(self) -> str | None:
        """The session the running commands speak for."""
        return self._session

    @property
    def sequence(self) -> int:
        return self._sequence

    @property
    def validity_s(self) -> float:
        return self._validity

    # -- lifecycle ----------------------------------------------------------

    def start(self) -> str:
        """Leave standby: open the session the following commands speak for."""
        self._require(STANDBY, "start")
        if self._project.completed:
            raise HostError("the previous run completed; reset before starting another")
        self._session = secrets.token_hex(8)
        self._sequence = 0
        self._began = self.adapter.time
        self._timings = Timings(1 / self._project.control_hz)
        self._state = RUNNING
        return self._session

    def tick(self) -> TickReport:
        """Run one control period: state, graph, command, adapter."""
        self._require(RUNNING, "tick")
        adapter = self.adapter
        state = adapter.state()
        self.steps += 1
        started = (self.steps, state.stamp)
        self._timings.began()
        invalid = [item.name for item in state.inputs if not item.valid]
        if invalid:
            return self._fault(
                *started, f"input {invalid[0]!r} is not valid; no normal command was sent"
            )
        try:
            if adapter.remote:  # the state came from elsewhere: mirror it before the graph reads
                self._project.reflect(state, adapter.actuation)
            result = self._project.compute()
            frame = self._command(result, state)
        except ProjectNotSupported as error:
            return self._fault(*started, str(error))
        except Exception as error:
            self._fault(*started, f"the controller raised {type(error).__name__}: {error}")
            raise
        self._timings.computed()
        receipt = adapter.command(frame)
        self._timings.answered()
        if not receipt.accepted:
            self.rejected += 1
            return self._fault(
                *started, f"command {frame.sequence} was refused: {receipt.reason}",
                sequence=frame.sequence, receipt=receipt,
            )
        self.accepted += 1
        period = adapter.advance()
        if period is None:  # a remote adapter said nothing for a whole period
            return self._fault(
                *started, "the adapter is silent: no state arrived for this control period",
                sequence=frame.sequence, receipt=receipt,
            )
        if period.status != ACTIVE and not _before_the_frame(period, receipt):
            # the adapter ended the command itself
            return self._fault(
                *started, f"the adapter {period.status}: {period.reason}",
                sequence=frame.sequence, receipt=receipt, period=period,
            )
        ended = None
        if result.completed:
            ended = "the run completed"
            self._state = STOPPING
            self._send_stop()
            self._state = STANDBY
        return TickReport(
            self.steps, state.stamp, frame.sequence, receipt, period, ended
        )

    def stop(self) -> Receipt:
        """End the run: send a stop frame, then release the adapter."""
        self._require(RUNNING, "stop")
        self._state = STOPPING
        receipt = self._send_stop()
        self._state = STANDBY
        return receipt

    def recover(self) -> None:
        """Leave fault. The physics state is kept; ``reset`` restores the start."""
        self._require(FAULT, "recover")
        self._state = STANDBY
        self._reason = None

    def reset(self) -> None:
        """Back to the start state: physics, graph and adapter generation."""
        self._require(STANDBY, "reset")
        self._reset_all()

    def run(self, seconds: float) -> RunSummary:
        """Start, tick for ``seconds`` of simulated time, and stop if the run
        is still going. A fault ends it early and is reported, not raised."""
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or not seconds > 0:
            raise HostError(f"seconds must be a positive number, not {seconds!r}")
        self.start()
        for _ in range(math.floor(seconds * self._project.control_hz + 1e-9)):
            if self._state != RUNNING:
                break
            self.tick()
        if self._state == RUNNING:
            self.stop()
        return self._summary(self._reason)

    def interrupt(self) -> RunSummary:
        """A run ended by an interrupt — Ctrl-C on this host, or the service
        that started it ending the run: stopped as ``stop`` does, its stop
        frame sent, and reported as a run's end is — early, and said so."""
        if self._state == RUNNING:
            self.stop()
        elif self._state == STOPPING:  # interrupted on its way out: the frame may not have gone
            self._send_stop()
            self._state = STANDBY
        else:
            raise HostError(f"cannot interrupt while the host is {self._state}")
        return self._summary("stopped by an interrupt")

    def _summary(self, reason: str | None) -> RunSummary:
        final = self.adapter.state()
        began = final.stamp if self._began is None else self._began
        return RunSummary(
            final.stamp - began, self.steps, self.accepted, self.rejected,
            self._state, reason, {item.name: item.position for item in final.joints},
            None if self._timings is None else self._timings.report(),
        )

    def close(self) -> None:
        """Stop a running host and release the project."""
        try:
            if self._state == RUNNING:
                self.stop()
        finally:
            self._project.close()
            self._state = DISCONNECTED

    def __enter__(self) -> ControlHost:
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    # -- internals ----------------------------------------------------------

    def _readiness(self) -> str | None:
        if not self._project.has_plan():
            return (
                "the project registered no controller plan; OMO runs graph projects "
                "(PolicyController), not Python Controller.step projects"
            )
        if self._project.requests_own_resets():
            return "the plan asks for its own resets (resetOnChange); OMO resets only between runs"
        return None

    def _reset_all(self) -> None:
        self._project.reset()
        self.adapter.reset()
        self._sequence = 0
        self._reason = None

    def _require(self, state: str, action: str) -> None:
        if self._state != state:
            raise HostError(f"cannot {action} while the host is {self._state}")

    def _command(self, result: ComputeResult, state: RobotState) -> CommandFrame:
        adapter = self.adapter
        if result.pd is not None:
            mode, targets = POSITION_PD, self._pd_targets(result.pd)
        else:
            mode, targets = EFFORT, self._effort_targets(result.control)
        self._sequence += 1
        return CommandFrame(
            adapter.target_id, adapter.generation, self._session,
            self._controller, self._task, self._sequence,
            state.stamp + self._validity, CONTROL, mode, tuple(targets),
        )

    def _pd_targets(self, pd: dict) -> list[tuple[str, PositionPd]]:
        """Name the plan's PD buffers. They are indexed by actuator, so a
        joint is found through the actuator that drives it — never through
        the plan's slot order."""
        adapter = self.adapter
        targets = []
        for slot in range(len(pd["target"])):
            actuator = int(pd["ctrl_indices"][slot])
            name = adapter.joint_of(actuator)
            if name is None:
                raise ProjectNotSupported(
                    f"the plan writes actuator {actuator}, which drives no commanded joint"
                )
            entry = adapter.actuation[name]
            if int(pd["qpos_indices"][slot]) != entry.qpos or int(pd["qvel_indices"][slot]) != entry.dof:
                raise ProjectNotSupported(
                    f"the plan reads joint {name!r} at other model indices than the adapter"
                )
            targets.append(
                (
                    name,
                    PositionPd(
                        q_des=float(pd["target"][slot]),
                        dq_des=0.0,
                        kp=float(pd["kps"][slot]),
                        kd=float(pd["kds"][slot]),
                        tau_ff=0.0,
                        tau_min=float(pd["effort_min"][slot]),
                        tau_max=float(pd["effort_max"][slot]),
                    ),
                )
            )
        self._require_every_joint([name for name, _ in targets])
        return targets

    def _effort_targets(self, control) -> list[tuple[str, Effort]]:
        """Name a raw actuator vector. It must map one to one onto the
        commanded joints; anything else would be silently left unwritten."""
        if control is None:
            raise ProjectNotSupported("the plan produced no control output")
        adapter = self.adapter
        if len(control) != len(adapter.joints):
            raise ProjectNotSupported(
                f"the plan writes {len(control)} actuators and the adapter commands "
                f"{len(adapter.joints)} joints; a raw control output must map one to one"
            )
        return [
            (name, Effort(tau=float(control[entry.actuator])))
            for name, entry in adapter.actuation.items()
        ]

    def _require_every_joint(self, names: list[str]) -> None:
        if len(set(names)) != len(names):
            raise ProjectNotSupported("the plan writes one joint twice")
        missing = [name for name in self.adapter.joints if name not in names]
        if missing:
            raise ProjectNotSupported(
                f"the plan commands {len(names)} joints; the adapter also has "
                + ", ".join(missing)
            )

    def _fault(
        self,
        step: int,
        stamp: float,
        reason: str,
        *,
        sequence: int | None = None,
        receipt: Receipt | None = None,
        period: PeriodReport | None = None,
    ) -> TickReport:
        self._state = STOPPING
        self._send_stop()
        self._state = FAULT
        self._reason = reason
        return TickReport(step, stamp, sequence, receipt, period, reason)

    def _send_stop(self) -> Receipt:
        adapter = self.adapter
        frame = CommandFrame(
            adapter.target_id, adapter.generation, self._session,
            self._controller, self._task, self._sequence, math.inf, STOP, "", (),
        )
        receipt = adapter.command(frame)
        adapter.release()
        return receipt


def _before_the_frame(period: PeriodReport, receipt: Receipt) -> bool:
    """Whether a period's report was sampled before the adapter took the
    frame its receipt answers. Only an idle report can be: the adapter is
    active from the moment it accepts a control frame, and both stamps are
    read on its clock. An adapter that runs its own periods publishes one
    such state whenever its period falls between the frame's state and the
    frame — over ROS 2 that happened to the first command of a run
    (2026-12-10), and reading it as a verdict stopped every run at its first
    tick."""
    return period.status == IDLE and period.stamp <= receipt.stamp
