"""Run a compiled BotLab graph from adapter snapshots.

Only the adapter steps physics. Web HIL samples the latest observation on
the board clock and overlaps one receipt with the next computation. Native
adapters keep their explicit state/command/advance cycle.

A fault requests a stop. An unconfirmed stop leaves the host in fault,
with recovery and reset blocked. A confirmed remote stop ends the command
but requires a fresh generation before another session.
"""

from __future__ import annotations

import itertools
import math
import secrets
from dataclasses import dataclass

from ._errors import AdapterError, HostError
from .botlab_project import CompiledProject, ProjectNotSupported
from .contract import (
    ACTIVE,
    IDLE,
    PROJECT_MODES,
    STOP,
    CommandFrame,
    PeriodReport,
    Receipt,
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
    stop_confirmed: bool | None = None
    released: bool = False


class ControlHost:
    """Drive one BotLab project through one adapter.

    ``adapter`` defaults to a :class:`SimAdapter` on the project's own MuJoCo
    state. An adapter in another process offers the same calls
    (:class:`omo.remote.RemoteAdapter`) and reports ``remote``. ``validity_s`` is how
    long a command stays executable after the state it was computed from;
    two control periods by default. Web HIL holds the latest project target
    until replaced or stopped, irrespective of this native deadline.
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
            if not math.isfinite(self._validity) or not self._validity > 0:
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
            self.stop_confirmed: bool | None = None
            self.released = False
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

    def start(self, *, record_timings: bool = True) -> str:
        """Leave standby: open the session the following commands speak for."""
        self._require(STANDBY, "start")
        if self._project.completed:
            raise HostError("the previous run completed; reset before starting another")
        if self.stop_confirmed is True:
            raise HostError("the previous session ended; reset before starting another")
        self._session = secrets.token_hex(8)
        self.stop_confirmed = None
        self.released = False
        self._sequence = 0
        self._began = self.adapter.time
        self._due = None
        self._pending = None
        self._timings = Timings(1 / self._project.control_hz, history=record_timings and not self._web_hil)
        self._state = RUNNING
        return self._session

    def tick(self, *, parameters=None, commands=None) -> TickReport:
        """Run one control period: state, graph, command, adapter."""
        return self._tick(parameters, commands, pipeline=False)

    def _tick(self, parameters, commands, *, pipeline: bool) -> TickReport:
        self._require(RUNNING, "tick")
        adapter = self.adapter
        if self._web_hil:
            self._due = adapter.next_tick(self._due, self._timings.period_s)
            if self._pending and adapter.answered:
                failure = self._confirm_pending()
                if failure:
                    return failure
        state = (adapter.state() if adapter.remote
                 else adapter.snapshot(fields=self._project.observations.sim_fields))
        self.steps += 1
        started = (self.steps, state.stamp)
        self._timings.began()
        if self._web_hil and state.status not in (IDLE, ACTIVE):
            return self._fault(*started, f"the adapter {state.status}: {state.reason}")
        invalid = [item.name for item in state.inputs if not item.valid]
        if invalid:
            return self._fault(
                *started, f"input {invalid[0]!r} is not valid; no normal command was sent"
            )
        try:
            if (state.target_id, state.generation) != self._binding:
                raise AdapterError("state does not belong to the bound target and generation")
            result = self._project.compute(
                state, simulation=True, parameters=parameters, commands=commands,
            )
            frame = self._project.output.frame(
                state, result, session=self._session, sequence=self._sequence + 1,
                validity_s=self._validity, controller=self._controller, task=self._task,
            )
        except (ProjectNotSupported, AdapterError) as error:
            return self._fault(*started, str(error))
        except Exception as error:
            self._fault(*started, f"the controller raised {type(error).__name__}: {error}")
            raise
        self._timings.computed()
        if self._web_hil:
            # No backlog. An outstanding receipt can overlap this computation
            # but must match before another control may leave the host.
            failure = self._confirm_pending()
            if failure:
                return failure
        self._sequence = frame.sequence
        if self._web_hil:
            telemetry = self._project.telemetry() | self._timings.latest_ms()
            telemetry["receipt_ms"] = adapter.receipt_ms
            if pipeline and not result.completed:
                receipt = adapter.submit(frame, telemetry=telemetry)
                if receipt is None:
                    self._pending = (*started, frame.sequence)
                    return TickReport(*started, frame.sequence, None, None, None)
            else:
                receipt = adapter.command(frame, telemetry=telemetry)
        else:
            receipt = adapter.command(frame)
        self._timings.answered()
        if not receipt.accepted:
            self.rejected += 1
            return self._fault(
                *started, f"command {frame.sequence} was refused: {receipt.reason}",
                sequence=frame.sequence, receipt=receipt,
            )
        self.accepted += 1
        period = None if self._web_hil else adapter.advance()
        if not self._web_hil and period is None:
            return self._fault(
                *started, "the adapter is silent: no state arrived for this control period",
                sequence=frame.sequence, receipt=receipt,
            )
        if period and period.status != ACTIVE and not _before_the_frame(period, receipt):
            # the adapter ended the command itself
            return self._fault(
                *started, f"the adapter {period.status}: {period.reason}",
                sequence=frame.sequence, receipt=receipt, period=period,
            )
        ended = None
        if result.completed:
            self.stop()
            ended = self._reason or "the run completed"
        return TickReport(
            self.steps, state.stamp, frame.sequence, receipt, period, ended
        )

    def _confirm_pending(self) -> TickReport | None:
        if not self._pending:
            return None
        step, stamp, sequence = self._pending
        receipt = self.adapter.confirm()
        self._pending = None
        if receipt.accepted:
            self.accepted += 1
            return None
        self.rejected += 1
        return self._fault(
            step, stamp, f"command {sequence} was refused: {receipt.reason}",
            sequence=sequence, receipt=receipt,
        )

    def stop(self) -> Receipt:
        """End the run, recording stop acknowledgement separately from release."""
        self._require(RUNNING, "stop")
        self._state = STOPPING
        receipt = self._send_stop()
        self._state = STANDBY if self.stop_confirmed else FAULT
        return receipt

    def recover(self) -> None:
        """Leave fault. The physics state is kept; ``reset`` restores the start."""
        self._require(FAULT, "recover")
        if self.stop_confirmed is False:
            raise HostError("stop is unconfirmed; cannot recover or switch targets")
        self._state = STANDBY
        self._reason = None

    def reset(self) -> None:
        """Back to the start state: physics, graph and adapter generation."""
        self._require(STANDBY, "reset")
        self._reset_all()

    def run(self, seconds: float | None) -> RunSummary:
        """Run for the requested control steps, or until stopped when no
        duration was requested. Project completion and faults still end a run."""
        if seconds is None:
            ticks = itertools.count()
        elif isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or not math.isfinite(seconds) or seconds <= 0:
            raise HostError(f"seconds must be a positive number, not {seconds!r}")
        else:
            ticks = range(math.floor(seconds * self._project.control_hz + 1e-9))
        self.start(record_timings=seconds is not None)
        for _ in ticks:
            if self._state != RUNNING:
                break
            self._tick(None, None, pipeline=self._web_hil)
        if self._state == RUNNING and not self._confirm_pending():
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
            self._state = STANDBY if self.stop_confirmed else FAULT
        else:
            raise HostError(f"cannot interrupt while the host is {self._state}")
        return self._summary(self._reason or "stopped by an interrupt")

    def _summary(self, reason: str | None) -> RunSummary:
        final = self.adapter.state()
        began = final.stamp if self._began is None else self._began
        return RunSummary(
            final.stamp - began, self.steps, self.accepted, self.rejected,
            self._state, reason, {item.name: item.position for item in final.joints},
            None if self._timings is None else self._timings.report(),
            self.stop_confirmed, self.released,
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
        try:
            info = self.adapter.info if self.adapter.remote else None
            self._project.prepare(info)
            # Only the browser advertises both project output modes.
            self._web_hil = (info is not None and info.target_id == "sim"
                             and set(info.modes) == set(PROJECT_MODES))
            if self.adapter.remote:
                self._project.observations.validate(
                    self.adapter.state(), simulation=True, before_subscription=self._web_hil,
                )
        except (ProjectNotSupported, AdapterError) as error:
            return str(error)
        return None

    def _reset_all(self) -> None:
        self._project.reset(reset_physics=not self.adapter.remote)
        if self._web_hil:
            generation = self.adapter.reset(project=self._project.web_subscription())
            self._project.observations.validate(self.adapter.state(), simulation=True)
        else:
            generation = self.adapter.reset()
        self._binding = (self.adapter.target_id, generation)
        self.stop_confirmed = None
        self.released = False
        self._sequence = 0
        self._reason = None

    def _require(self, state: str, action: str) -> None:
        if self._state != state:
            detail = f": {self._reason}" if self._reason else ""
            raise HostError(f"cannot {action} while the host is {self._state}{detail}")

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
            *self._binding, self._session,
            self._controller, self._task, self._sequence, math.inf, STOP, "", (),
        )
        self.stop_confirmed = False
        try:
            receipt = adapter.command(frame)
        except (RuntimeError, OSError) as error:
            receipt = Receipt(False, frame.sequence, str(error), adapter.time)
        if receipt.accepted and (not adapter.remote or receipt.answers(frame)):
            self.stop_confirmed = True
            adapter.release()
            # A remote STOP acknowledges cessation only. The next explicit
            # reset is what releases its session on the other side.
            self.released = not adapter.remote
        else:
            self._reason = f"stop unconfirmed: {receipt.reason or 'receipt mismatch'}"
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
