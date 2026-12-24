"""Sender-side interlocks and explicit local control handoff for a trusted device profile.

The local adapter owns the clock, live inspection and command writer.
There is no transport or motor command writer here.
"""

from __future__ import annotations

import math
import threading
from collections.abc import Callable
from dataclasses import dataclass, replace
from queue import Empty

from botlab.compat import zip

from .. import _clock as time
from .. import authority
from .._errors import AuthorityError
from ..adapter import CALIBRATION_SCHEMA, Manifest
from ..authority import Authority, Runner
from ..contract import CONTROL, EFFORT, STOP, CommandFrame, Receipt, _number, check_frame
from .graph import describe
from .proposals import output_gate
from .samples import map_recording
from .timing import (
    DAMPING_TIMEOUT_S,
    NO_EXPIRY,
    StartupTiming,
    command_deadline,
    deadline_error,
    topic_timeout,
)


@dataclass(frozen=True)
class MotionConsent:
    """Operator intent for this device and run. Hardware checks are independent."""

    target: str
    generation: int


@dataclass(frozen=True)
class Health:
    """Local sender clock, independent of ROS, simulation and project time."""

    stamp: float
    other_writers: int | None = None
    takeover: bool | None = None
    device_ok: bool | None = None
    inputs_fresh: bool | None = None
    control_connected: bool | None = None
    input_issue: str | None = None
    # stamp identifies the selected measurement. A multi-topic receiver can
    # progress on individual channels before another coherent sample exists.
    topic_receipts: tuple[tuple[str, float], ...] = ()


class Supervisor:
    """One session. All transitions are serialized by the sender, never by the controller."""

    def __init__(self, manifest: Manifest, target: str, generation: int, session: str, *,
                 ttl_s: float | None, health_s: float | None, confirmation_s: float, clock=time.monotonic):
        for duration in (confirmation_s, *(v for v in (ttl_s, health_s) if v is not None)):
            if type(duration) not in (int, float) or not math.isfinite(duration) or duration <= 0:
                raise AuthorityError("sender timeouts must be positive and finite")
        if (not all(isinstance(item, str) and item.strip() for item in (target, session))
                or type(generation) is not int or generation < 0):
            raise AuthorityError("missing target, generation or session")
        self.manifest, self.target, self.generation, self.session = manifest, target, generation, session
        self.ttl, self.health_s, self.confirmation_s = ttl_s, health_s, confirmation_s
        self.clock = clock
        self.phase, self.reason = "disabled", None
        self.pending: CommandFrame | None = None
        self.pending_requested_at = self._requested_at = None
        self.pending_after = 0.
        self.sent_sequence: int | None = None
        self.first_control_at: float | None = None
        self.stop_sent = self.stop_confirmed = self.released = False
        self.damping_sent = self.cancelled_before_control = False
        self._deadline = math.inf
        self._periodic = False
        self._last = -math.inf
        self._stop = None
        self._sent_at = None
        self._applied_at = None
        self._previous = None
        self._managed = None
        self._authority = None

    def lifecycle_report(self) -> dict | None:
        return self._authority.summary() if self._authority is not None else None

    @property
    def target_timeout(self):
        return self._target_timeout

    @property
    def output_deadline(self) -> float | None:
        """The currently published target's fixed end, independent of any pending proposal."""
        return self._deadline if self.phase == "active" and math.isfinite(self._deadline) else None

    def _preflight(self, consent):
        calibration = self.manifest.calibration
        raw = self.manifest.permits_sensor_coordinates(self.target)
        if self.phase != "disabled" or self.manifest.output_pending or (not calibration and not raw):
            raise AuthorityError("session not disabled or manifest still pending")
        if not raw and (calibration["schema"] != CALIBRATION_SCHEMA or calibration["device_id"] != self.target):
            raise AuthorityError("calibration does not match the target")
        if self.manifest.unverified_protection:
            raise AuthorityError("machine protection unverified")
        if (not isinstance(consent, MotionConsent) or type(consent.generation) is not int
                or consent.target != self.target or consent.generation != self.generation):
            raise AuthorityError("motion confirmation missing or belongs to another run")
        slew = self.manifest.document["limits"].get("slew")
        if slew is not None and (not isinstance(slew, dict)
                                 or set(slew) != set(self.manifest.document["joints"]["canonical_order"])
                                 or any(not _number(rate) or rate <= 0 for rate in slew.values())):
            raise AuthorityError("limits.slew: expected a positive finite rate for every joint")
        # The lifetime of a published target is independent of the budget
        # for delivering a newly computed frame. Repeats never extend it.
        watchdog = self.manifest.document["protection"].get("sender_watchdog") or {}
        timeout = watchdog.get("target_timeout_s", 0.)
        if "target_timeout_s" in watchdog and (not _number(timeout) or timeout <= 0):
            raise AuthorityError("invalid target timeout")
        self._target_timeout = timeout
        return calibration

    def acquire_and_arm(self, inspect_health: Callable[[], tuple[dict, Health]],
                        consent: MotionConsent | None = None, *,
                        runner: Runner | None = None, sleep=time.sleep,
                        check: Callable[[], None] | None = None, startup: StartupTiming | None = None):
        """Run on_start under the device lock, then inspect the live command path.

        Authorization must cover this exact trusted profile, including every command.
        On success the lock stays with the sender through writer withdrawal and on_stop.
        """
        self._preflight(consent)
        lifecycle = self.manifest.lifecycle
        if lifecycle is None or describe(self.manifest)["differences"]:
            raise AuthorityError("device handoff profile incomplete")
        if runner is None:
            runner = authority.run_command
        if (not callable(inspect_health) or not callable(runner) or not callable(sleep)
                or (check is not None and not callable(check))):
            raise AuthorityError("invalid handoff callbacks")
        lock = authority.device_lock()
        seat = None
        try:
            if check:
                check()
            # Only wrap on_start. Rollback and on_stop use the original runner.
            start_runner = startup.time_commands(runner) if startup else runner
            seat = authority.acquire(lifecycle, start_runner, clock=self.clock, sleep=sleep, check=check)
            acquired = self.clock()
            if check:
                check()
            inspection, health = inspect_health()
            if check:
                check()
            captured = inspection.get("captured_at")
            if (type(captured) not in (int, float) or not isinstance(health, Health)
                    or type(health.stamp) not in (int, float) or not math.isfinite(acquired)
                    or captured < acquired or health.stamp < acquired):
                raise AuthorityError("inspection and health must follow takeover")
            self._managed = lock, runner, sleep
            self.arm(inspection, seat, health, consent)
        except BaseException as error:
            # A failed inspection never established control. In a damping
            # plan neither the passive step nor a later restart is eligible.
            if seat is None or seat.session is None:
                try:
                    if seat is not None and lifecycle.damping:
                        self._authority = seat
                        self._fault(str(error) or type(error).__name__)
                        seat.report = authority.ReleaseReport(0, self.reason)
                    elif seat is not None:
                        report = authority.release(seat, lifecycle, runner, clock=self.clock, sleep=sleep)
                        if report.failed:
                            self._fault(f"{error}. {report.failed}")
                            raise AuthorityError(self.reason) from error
                finally:
                    self._managed = None
                    lock.close()
            raise

    def arm(self, inspection, authority: Authority, health: Health,
            consent: MotionConsent | None = None):
        """Bind an externally acquired authority. Its caller also owns on_stop."""
        calibration = self._preflight(consent)
        if (not isinstance(authority, Authority) or authority.report is not None
                or authority.session is not None or authority.lifecycle != self.manifest.lifecycle):
            raise AuthorityError("missing, mismatched or already used authority")
        expected = describe(self.manifest)
        if (inspection.get("action") != "inspect" or inspection.get("graph_checked") is not True
                or inspection.get("differences") != [] or expected["differences"]
                or inspection.get("adapter") != self.manifest.document["adapter"]
                or inspection.get("calibration_version") != (calibration or {}).get("version")
                or len(inspection.get("endpoints", [])) != len(expected["endpoints"])):
            raise AuthorityError("live graph inspection did not pass")
        for ep, observed in zip(expected["endpoints"], inspection["endpoints"], strict=True):
            if (not observed.get("observed") or observed.get("writers")
                    or any(observed.get(k) != value for k, value in ep.items())):
                raise AuthorityError(f"inspection mismatch: {ep['role']}")
        measured = map_recording(self.manifest, self.target, inspection)[-1]
        gate = output_gate(self.manifest, measured)
        slew = self.manifest.document["limits"].get("slew")
        now = self.clock()
        captured = inspection.get("captured_at")
        if (not _number(captured) or now < captured
                or (self.health_s is not None and now - captured >= self.health_s)):
            raise AuthorityError("stale or undated inspection")
        problem = self._problem(health, now)
        if problem or health.inputs_fresh is not True or health.control_connected is not True:
            raise AuthorityError(problem or health.input_issue or "input state or controller unavailable")
        self._gate = replace(gate, generation=self.generation, session=self.session)
        self._slew = dict(slew) if slew is not None else None
        self._authority = authority
        authority.session = self.session
        self._last, self._health = now, health
        # Live replacement timing starts only after the first confirmed write.
        self._deadline = math.inf if self.manifest.live_mode else command_deadline(now, self.ttl)
        self.phase = "armed"

    def _problem(self, health, now):
        if not math.isfinite(now) or now < self._last:
            return "invalid sender clock"
        if (not isinstance(health, Health) or not _number(health.stamp) or now < health.stamp):
            return "sender health unknown or stale"
        if not self._periodic:
            if health.topic_receipts:
                if issue := topic_timeout(health.topic_receipts, now, self.health_s):
                    return issue
            elif self.health_s is not None and now >= health.stamp + self.health_s:
                return deadline_error("sender health stale", health.stamp, now, health.stamp + self.health_s)
        if type(health.other_writers) is not int or health.other_writers != 0:
            return "single writer not confirmed"
        # Unsupported feedback stays unknown. A declared signal must still
        # be present and valid; explicit faults are never ignored.
        fields = self.manifest.document["io"]["joint_state"]["fields"]
        if health.takeover is not False and (health.takeover is not None or "manual_takeover" in fields):
            return "manual takeover or invalid takeover status"
        if health.device_ok is not True and (health.device_ok is not None or "device_ok" in fields):
            return "device unavailable"
        return None

    def _fault(self, reason):
        self.phase, self.reason, self.pending = "fault", reason, None

    def tick(self, health: Health | None = None):
        """Poll even without input. Health updates and retransmissions never extend a command."""
        if self.phase in ("fault", "released", "disabled"):
            return
        now = self.clock()
        if self.phase == "releasing":
            if not math.isfinite(now) or now < self._last or now >= self._deadline:
                self._fault("release not confirmed")
            return
        if health is not None:
            if (isinstance(health, Health) and isinstance(health.stamp, (int, float))
                    and health.stamp < self._health.stamp):
                self._fault("out-of-order sender health")
                return
            self._health = health
        problem = self._problem(self._health, now)
        self._last = now
        if problem or self._authority.report is not None:
            # With no proven authority or device, even a new STOP write is unsafe.
            self._fault(problem or "authority lost")
        elif self.phase == "stopping":
            if now >= self._deadline:
                self._fault("stop not confirmed")
        elif self._health.inputs_fresh is not True:
            self._request_stop(self._health.input_issue or "stale input")
        elif self._health.control_connected is not True:
            self._request_stop("control link lost")
        # The native writer checks the live cache and both deadlines on the
        # actual write clock. A delayed Python poll may precede its receipt.
        elif not self._periodic and (now >= self._deadline or (self.pending and now >= self.pending.expires_at)):
            started, deadline = self._requested_at, self._deadline
            if self.pending and self.pending.expires_at < deadline:
                started, deadline = self.pending_requested_at, self.pending.expires_at
            reason = "command expired"
            if started is not None:
                if self.manifest.live_mode and self.phase == "active" and deadline == self._deadline:
                    reason = "command expired since first publish"
                reason = deadline_error(reason, started, now, deadline)
            self._request_stop(reason)

    def submit(self, frame: CommandFrame, *, retransmission: bool = False,
               requested_at: float | None = None):
        phase = self.phase
        self.tick()
        if self.phase not in ("armed", "active"):
            if phase in ("armed", "active") and self.reason:
                raise AuthorityError(self.reason)
            raise AuthorityError(f"cannot submit while {self.phase}")
        problem = check_frame(frame, self._gate, now=self._last)
        if problem:
            if (requested_at is not None and frame.kind == CONTROL and _number(frame.expires_at)
                    and self._last >= frame.expires_at):
                problem = deadline_error("command expired before submit", requested_at, self._last, frame.expires_at)
            raise AuthorityError(problem)
        if frame.kind == STOP:
            self._request_stop("requested", frame)
            return
        if self.pending is not None:
            raise AuthorityError("previous send still unconfirmed")
        if not math.isfinite(frame.expires_at) or frame.expires_at > command_deadline(self._last, self.ttl):
            raise AuthorityError("command exceeds sender lifetime")
        if self._previous is not None and frame.mode != self._previous.mode:
            raise AuthorityError("mode change requires a new session")
        if retransmission and (self._previous is None or frame.expires_at > self._deadline
                               or (not self.manifest.live_mode and frame.expires_at != self._deadline)):
            raise AuthorityError("retransmission requires the original command deadline")
        advance_slew = not retransmission or frame.targets != self._previous.targets
        earliest = 0.
        if advance_slew and self._previous is not None and self._slew is not None:
            previous = dict(self._previous.targets)
            field = "tau" if frame.mode == EFFORT else "q_des"
            # A held target doesn't consume the next policy step's time budget.
            # A change from reapplying a drive limit still has one send interval.
            elapsed = self._last - (self._sent_at if retransmission else self._applied_at)
            for name, value in frame.targets:
                change = abs(getattr(value, field) - getattr(previous[name], field))
                if change > self._slew[name] * elapsed:
                    # Pipelined targets can be ready just after the previous
                    # receipt. Validate their rate at the source AND require
                    # the same spacing at the actual native publication.
                    due = self._applied_at + change / self._slew[name]
                    if (not self._periodic or retransmission or requested_at is None
                            or self.pending_requested_at is None or due >= frame.expires_at
                            or change > self._slew[name] * (requested_at - self.pending_requested_at)):
                        raise AuthorityError(f"joint {name}: exceeds slew limit")
                    earliest = max(earliest, due)
        self.pending_after = earliest
        self._advance_slew = advance_slew
        self._retransmission = retransmission
        self.pending_requested_at = (self._requested_at if retransmission and frame.expires_at == self._deadline
                                     else requested_at)
        self._submitted_at = self._last
        self.pending = frame

    def wait_for_request(self, mailbox):
        """Block on a local queue only until the earliest sender-side deadline.

        A stalled controller need never post another item. A sender process
        uses its own Health events and owns all transitions and confirmations.
        """
        while self.phase in ("armed", "active") and self.pending is None:
            self.tick()
            if self.phase not in ("armed", "active"):
                break
            receipts = self._health.topic_receipts
            next_check = min(t for _, t in receipts) if receipts else self._health.stamp
            deadline = min(self._deadline, command_deadline(next_check, self.health_s))
            try:
                timeout = None if deadline == NO_EXPIRY else min(threading.TIMEOUT_MAX, max(0, deadline - self.clock()))
                item = mailbox.get(timeout=timeout)
            except Empty:
                continue
            if isinstance(item, Health):
                self.tick(item)
            else:
                try:
                    self.submit(item)
                except AuthorityError as error:
                    if self.phase in ("armed", "active"):
                        self._request_stop(str(error))

    def _request_stop(self, reason, frame=None):
        self.reason, self.phase = reason, "stopping"
        self._deadline = self._last + self.confirmation_s
        self.pending = self._stop = frame or CommandFrame(
            self.target, self.generation, self.session, "omo", "supervisor",
            self.sent_sequence or 0, math.inf, STOP, "", (),
        )

    def confirm_sent(self, frame: CommandFrame, *, published_at=None):
        """Record a positive transport confirmation, never a mere proposal."""
        phase = self.phase
        if published_at is None:
            self.tick()
        else:
            # The native writer has already checked deadlines and completed
            # rcl_publish. Reacquiring the GIL does not change its receipt.
            if (frame is not self.pending or frame.kind != CONTROL or not _number(published_at)
                    or not max(self._submitted_at, self.pending_after) <= published_at <= self.clock()):
                raise AuthorityError("invalid periodic write receipt")
            self._last = max(self._last, published_at)
        if self.pending is None or frame != self.pending:
            if self.phase != phase and self.reason:
                raise AuthorityError(self.reason)
            raise AuthorityError("no matching send pending")
        self.pending = None
        self._sent_at = self._last if published_at is None else published_at
        if frame.kind == CONTROL:
            if not self._retransmission:
                self._requested_at = self.pending_requested_at
            if self.first_control_at is None:
                self.first_control_at = self._sent_at
            if self._advance_slew:
                self._applied_at = self._sent_at
            self._previous = frame
            self._gate = replace(self._gate, last_sequence=frame.sequence)
            self.phase, self.sent_sequence = "active", frame.sequence
            if self.manifest.live_mode:
                # Only the first confirmed write starts the replacement timer.
                if not self._retransmission:
                    if self.pending_requested_at is not None:
                        self._requested_at = self._sent_at
                    self._deadline = self._sent_at + self._target_timeout if self._target_timeout else math.inf
            else:
                self._deadline = frame.expires_at
        else:
            self.stop_sent = True

    def finish_commands(self, frame, detach_writer):
        """A withdrawn writer permits on_stop, without asserting a physical stop."""
        self.tick()
        if (self.phase != "stopping" or frame is None or self.pending is not frame or frame.kind != STOP
                or self._authority is None or self._authority.lifecycle.damping or self._authority.report is not None):
            raise AuthorityError("no matching command shutdown")
        self.pending = None
        try:
            detach_writer()
        except BaseException as exc:
            self._fault(f"writer withdrawal failed: {exc}")
            if self._managed is not None:
                lock, _, _ = self._managed
                self._managed = None
                lock.close()
            raise
        self._authority.writer_detached = True
        self._release()

    def finish_damping(self, reason, damp, detach_writer):
        """Finish a healthy run without treating ROS publication as a stop receipt."""
        self.tick()
        step = self._authority.lifecycle.damping if self._authority else None
        if (self.phase not in ("armed", "active") or not step or self.pending is not None
                or reason not in ("completed", "requested") or self._managed is None):
            raise AuthorityError("cannot start damping in the current state")
        self.reason = reason
        self._damp(step, damp, detach_writer)
        self._release()

    def abort_output(self, frame, damp, detach_writer):
        """Withdraw a failed writer. Damping requires a confirmed control write."""
        self.tick()
        if (self.phase != "stopping" or self.pending is not frame or self._managed is None
                or not self._authority.lifecycle.damping or self._authority.report is not None):
            raise AuthorityError("no matching output session for fault cleanup")
        self.pending = None
        try:
            if self._previous is None:
                # A first publish may have failed in transit. The port reports
                # whether it was attempted. Neither case proves a physical stop.
                self._fault(self.reason)
                detach_writer()
                return
            self._damp(self._authority.lifecycle.damping, damp, detach_writer)
            self._fault(f"{self.reason}; damping sent, physical stop unconfirmed")
        finally:
            self._authority.report = authority.ReleaseReport(int(self.damping_sent), self.reason)
            lock, _, _ = self._managed
            self._managed = None
            lock.close()

    def _damp(self, step, damp, detach_writer):
        self.phase = "damping"
        # The policy no longer owns the target or refreshes its TTL. The port
        # checks new hardware samples and writer exclusivity on every tick.
        self._deadline = self._last + step.duration_s + (self.health_s or DAMPING_TIMEOUT_S)
        try:
            if self._previous is not None and damp(step) is not True:
                raise AuthorityError("damping publication failed")
            detach_writer()
            now = self.clock()
            if not self._last <= now < self._deadline:
                raise AuthorityError("damping timed out")
            self._last = now
        except BaseException as exc:
            self._fault(f"on_stop[0]: {exc}")
            raise
        self._authority.damping_sent = self.damping_sent = self._previous is not None
        self._authority.cancelled_before_control = self.cancelled_before_control = self._previous is None

    def confirm_stop(self, receipt: Receipt, *, device_stopped: bool):
        self.tick()
        if self.phase != "stopping" or not self.stop_sent:
            raise AuthorityError("no stop sent and awaiting confirmation")
        if not isinstance(receipt, Receipt) or not receipt.answers(self._stop):
            raise AuthorityError("receipt does not answer this stop")
        if (type(receipt.stamp) not in (int, float)
                or not self._sent_at <= receipt.stamp <= self._last):
            raise AuthorityError("stop receipt outside the sender confirmation window")
        if receipt.accepted is not True or device_stopped is not True:
            self._fault("device stop not confirmed")
            return
        self._authority.stop_confirmed = self.stop_confirmed = True
        self._release()

    def _release(self):
        self._deadline = self._last + self.confirmation_s
        self.phase = "releasing"
        if self._managed is not None:
            lock, runner, sleep = self._managed
            self._managed = None
            try:
                lifecycle = self._authority.lifecycle
                self._deadline += len(lifecycle.on_stop) * lifecycle.command_timeout_s
                report = authority.release(self._authority, lifecycle, runner, clock=self.clock, sleep=sleep)
                self.confirm_release(ownership_returned=not report.failed)
            except BaseException:
                self._fault("on_stop failed")
                raise
            finally:
                lock.close()

    def confirm_release(self, *, ownership_returned: bool):
        self.tick()
        if self.phase != "releasing":
            raise AuthorityError("no release awaiting confirmation")
        report = self._authority.report
        if ownership_returned is not True or report is None or report.failed:
            self._fault((report and report.failed) or "on_stop not confirmed")
            return
        self.phase, self.released = "released", True
