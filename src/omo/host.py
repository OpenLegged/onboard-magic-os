"""Run a compiled BotLab graph from adapter snapshots.

A control period consumes a RobotState, computes one CommandFrame, waits
for its receipt, then waits for the adapter's next state. Only the adapter
steps physics. Local and remote hosts use the same observation bindings.

A fault requests a stop. An unconfirmed stop leaves the host in fault,
with recovery and reset blocked. A confirmed remote stop ends the command
but requires a fresh generation before another session.
"""

from __future__ import annotations

import gc
import itertools
import math
import secrets
from dataclasses import dataclass

from ._errors import AdapterError, HostError
from .botlab_project import CompiledProject, ProjectNotSupported
from .contract import (
    ACTIVE,
    IDLE,
    STOP,
    CommandFrame,
    PeriodReport,
    Receipt,
)
from .remote import ResetRequested
from .sim import SimAdapter
from .timings import TimingReport, Timings

DISCONNECTED = "disconnected"
NOT_READY = "not_ready"
STANDBY = "standby"
RUNNING = "running"
STOPPING = "stopping"
FAULT = "fault"

#: How often a page is told the numbers it only displays.
DISPLAY_HZ = 10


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
    #: Control periods skipped in realtime while the controller was busy.
    skipped: int = 0
    #: Whether this run used the realtime clock.
    realtime: bool = False

    @property
    def skipped_states(self) -> int:
        return self.skipped

    @property
    def skipped_steps(self) -> int:
        return self.skipped


class ControlHost:
    """Drive one BotLab project through one adapter.

    ``adapter`` defaults to a :class:`SimAdapter` on the project's own MuJoCo
    state. An adapter in another process offers the same calls
    (:class:`omo.remote.RemoteAdapter`) and reports ``remote``. ``validity_s`` is how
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
        self._project = project if isinstance(project, CompiledProject) else CompiledProject(project)
        try:
            info = getattr(adapter, "info", None) if getattr(adapter, "remote", False) else None
            realtime = info is not None and info.web_hil and info.offers_realtime
            if validity_s is None:
                validity_s = (self._project.command_timeout_s if realtime
                              else 2.0 / self._project.control_hz)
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
                    torque_speed=self._project.torque_speed,
                    preset_limits=self._project.preset_limits,
                    limit_pd_target_to_joint_range=self._project.limit_pd_target_to_joint_range,
                )
            )
            self._realtime = False
            self._web_hil = False
            self._reason = self._readiness()
            self._state = NOT_READY if self._reason else STANDBY
            self._session: str | None = None
            self.stop_confirmed: bool | None = None
            self.released = False
            self._sequence = 0
            self.steps = 0
            self.accepted = 0
            self.rejected = 0
            self._skipped = 0
            self._began: float | None = None  # the adapter's clock when the run began
            self._timings: Timings | None = None  # the run's, on this host's clock
            self._gc_frozen = False  # whether gc.freeze() holds what the session began with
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

    @property
    def skipped(self) -> int:
        """Control periods skipped in the current run in realtime."""
        return self._skipped

    # -- lifecycle ----------------------------------------------------------

    def start(self, *, record_timings: bool = True) -> str:
        """Leave standby: open the session the following commands speak for."""
        self._require(STANDBY, "start")
        if self._project.completed:
            raise HostError("the previous run completed; reset before starting another")
        if self.stop_confirmed is True:
            raise HostError("the previous session ended; reset before starting another")
        return self._begin_session(record_timings)

    def _begin_session(self, record_timings: bool) -> str:
        self._session = secrets.token_hex(8)
        self.stop_confirmed = None
        self.released = False
        self._sequence = 0
        self._began = self.adapter.time
        self._advanced = 0
        self._skipped = 0
        self._told = None  # the states and keys the page last heard of
        self._timings = Timings(1 / self._project.control_hz, history=record_timings and not self._web_hil)
        self._freeze_gc()
        self._state = RUNNING
        return self._session

    def tick(self, *, parameters=None, commands=None) -> TickReport:
        """Run one control period: state, graph, command, adapter."""
        self._require(RUNNING, "tick")
        adapter = self.adapter
        state = (adapter.state() if adapter.remote
                 else adapter.snapshot(fields=self._project.observations.sim_fields))
        self.steps += 1
        started = (self.steps, state.stamp)
        self._timings.began()
        if self._web_hil:
            if state.status not in (IDLE, ACTIVE):
                return self._fault(*started, f"the adapter {state.status}: {state.reason}")
            if not self._realtime and state.sequence != self._sequence:
                return self._fault(*started, "simulation state does not match the last control")
        invalid = [item.name for item in state.inputs if not item.valid]
        if invalid:
            return self._fault(
                *started, f"input {invalid[0]!r} is not valid; no normal command was sent"
            )
        try:
            if (state.target_id, state.generation) != self._binding:
                raise AdapterError("state does not belong to the bound target and generation")
            generation = state.generation
            result = self._project.compute(
                state, simulation=True, parameters=parameters, commands=commands,
                reset=self._reset_web_scene if self._web_hil else None,
            )
            if self._binding[1] != generation:
                state = adapter.state()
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
        self._sequence = frame.sequence
        if self._web_hil:
            receipt = adapter.command(frame, telemetry=self._telemetry(result))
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
        period = adapter.advance()
        if period is None:
            return self._fault(
                *started, "the adapter is silent: no state arrived for this control period",
                sequence=frame.sequence, receipt=receipt,
            )
        if period.status != ACTIVE and (self._web_hil or not _before_the_frame(period, receipt)):
            # the adapter ended the command itself
            return self._fault(
                *started, f"the adapter {period.status}: {period.reason}",
                sequence=frame.sequence, receipt=receipt, period=period,
            )
        if self._realtime:
            self._sequence = adapter.sequence  # its repeats took numbers too
            self._count_skipped(state.stamp, period.stamp)
        self._advanced += 1
        ended = None
        if result.completed:
            self.stop()
            ended = self._reason or "the run completed"
        return TickReport(
            self.steps, state.stamp, frame.sequence, receipt, period, ended
        )

    def _telemetry(self, result) -> dict | None:
        """What goes to the page beside this step's command, or ``None``.

        Numbers it only displays go at ``DISPLAY_HZ``. What it acts on or
        counts goes with the step it happened in: a scene event, a state
        machine's switch, a change of the keys claimed, a compute past its
        period. A step that says nothing was therefore on time."""
        told = ([item["stateCode"] for item in result.decisions], result.claimed_keys)
        timings = self._timings.latest_ms()
        every = max(1, round(self._project.control_hz / DISPLAY_HZ))
        if (self._advanced % every and told == self._told and not result.scene_events
                and timings["compute_ms"] <= 1000 / self._project.control_hz):
            return None
        self._told = told
        return {**self._project.telemetry(), **timings, "receipt_ms": self.adapter.receipt_ms}

    def record(self) -> dict:
        """This step's numbers for the board's own timing record (``omo.hil.timing``):
        kept for every step, whether or not the page is told them."""
        step = self._project.last_result
        return {"compute_ms": self._timings.latest_ms()["compute_ms"],
                "calls": step.calls, "inference_ms": step.inference_ms}

    def stop(self) -> Receipt:
        """End the run, recording stop acknowledgement separately from release."""
        self._require(RUNNING, "stop")
        self._state = STOPPING
        try:
            receipt = self._send_stop()
            self._state = STANDBY if self.stop_confirmed else FAULT
        finally:
            self._unfreeze_gc()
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
            try:
                self.tick()
            except ResetRequested as request:
                # New policy state and simulation generation, same managed
                # process. The keeper retains control until this run exits.
                self._unfreeze_gc()  # what the reset drops is collected, then frozen afresh
                self._reset_all()
                self.steps = self.accepted = self.rejected = 0
                self._begin_session(record_timings=seconds is not None)
                request.confirm()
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
            self._state = STANDBY if self.stop_confirmed else FAULT
        else:
            raise HostError(f"cannot interrupt while the host is {self._state}")
        self._unfreeze_gc()
        return self._summary(self._reason or "stopped by an interrupt")

    def _summary(self, reason: str | None) -> RunSummary:
        final = self.adapter.state()
        began = final.stamp if self._began is None else self._began
        elapsed = (self._advanced / self._project.control_hz
                   if self._web_hil and not self._realtime else final.stamp - began)
        return RunSummary(
            elapsed, self.steps, self.accepted, self.rejected,
            self._state, reason, {item.name: item.position for item in final.joints},
            None if self._timings is None else self._timings.report(),
            self.stop_confirmed, self.released,
            self._skipped, self._realtime,
        )

    def close(self) -> None:
        """Stop a running host and release the project."""
        try:
            if self._state == RUNNING:
                self.stop()
        finally:
            self._unfreeze_gc()
            self._project.close()
            self._state = DISCONNECTED

    def __enter__(self) -> ControlHost:
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    # -- internals ----------------------------------------------------------

    def _grid(self, stamp: float) -> int:
        """The control-period grid point ``t0 + k*T`` a stamp belongs to."""
        origin = self._began
        if origin is None:
            return 0
        ratio = (stamp - origin) * self._project.control_hz
        nearest = round(ratio)
        if math.isclose(ratio, nearest, rel_tol=1e-6, abs_tol=1e-9):
            return int(nearest)
        return math.floor(ratio)

    def _count_skipped(self, before: float, after: float) -> None:
        """Count control grid points the page advanced past while we computed."""
        skipped = self._grid(after) - self._grid(before) - 1
        if skipped > 0:
            self._skipped += skipped

    def _readiness(self) -> str | None:
        info = self.adapter.info if self.adapter.remote else None
        self._web_hil = info is not None and info.web_hil
        self._realtime = self._web_hil and info.offers_realtime
        # Web HIL runs over reliable ordered TCP/WebSocket and the page holds the last
        # control across periods; repeating identical commands at 200 Hz only creates redundant traffic.
        try:
            self._project.prepare(info)
            # Compiling a large project can outlive the page's idle sample.
            # In HIL only the fresh, subscribed generation is an input.
            if self.adapter.remote and not self._web_hil:
                self._project.observations.validate(self.adapter.state(), simulation=True)
        except (ProjectNotSupported, AdapterError) as error:
            return str(error)
        return None

    def _reset_web_scene(self, reason=None, spec=None):
        """Discard any pre-reset output and resume at the new page sample."""
        subscription = self._project.web_subscription(realtime=self._realtime)
        if spec is not None:
            subscription["motionReset"] = spec
        generation = self.adapter.reset(project=subscription)
        self._binding = (self.adapter.target_id, generation)
        self._sequence = 0
        return self.adapter.state()

    def _freeze_gc(self) -> None:
        """Collect the load/reset garbage before the loop — a full collection inside
        it stalled a 200 Hz run on the board — then freeze what survives, as Instagram
        does, so the automatic collections inside it never rescan the modules and models
        the session began with. The controller's own cycles are still collected."""
        if self._gc_frozen:
            gc.unfreeze()
            self._gc_frozen = False
        gc.collect()
        gc.freeze()
        self._gc_frozen = True

    def _unfreeze_gc(self) -> None:
        """Thaw what :meth:`_freeze_gc` froze: a session's end, fault or close never leaves it frozen."""
        if self._gc_frozen:
            gc.unfreeze()
            self._gc_frozen = False

    def _reset_all(self) -> None:
        self._project.reset(reset_physics=not self.adapter.remote)
        if self._web_hil:
            self._project.observations.validate(self._reset_web_scene(), simulation=True)
        else:
            self._binding = (self.adapter.target_id, self.adapter.reset())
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
        try:
            self._send_stop()
        finally:
            self._unfreeze_gc()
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
