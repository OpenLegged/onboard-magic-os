"""Sender-side interlocks and explicit local control handoff for a trusted device profile.

The local adapter owns the clock, live inspection and physical stop confirmation.
There is no transport or motor command writer here.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass, replace
from queue import Empty

from .. import authority
from .._errors import AuthorityError
from ..adapter import CALIBRATION_SCHEMA, Manifest
from ..authority import Authority, Runner
from ..contract import CONTROL, EFFORT, STOP, CommandFrame, Receipt, check_frame
from .graph import describe
from .proposals import output_gate
from .samples import map_recording


@dataclass(frozen=True)
class Verification:
    """Explicit local evidence, never inferred from YAML or a clear graph alone."""

    authorized: bool = False
    takeover_tested: bool = False
    expiry_tested: bool = False
    independent_stop_tested: bool = False
    stop_receipt_tested: bool = False
    restoration_tested: bool = False
    project_compatible: bool = False


_UNVERIFIED = Verification()


@dataclass(frozen=True)
class Health:
    """Local sender clock, independent of ROS, simulation and project time."""

    stamp: float
    other_writers: int | None = None
    takeover: bool | None = None
    device_ok: bool | None = None
    inputs_fresh: bool | None = None
    control_connected: bool | None = None


class Supervisor:
    """One session. All transitions are serialized by the sender, never by the controller."""

    def __init__(self, manifest: Manifest, target: str, generation: int, session: str, *,
                 ttl_s: float, health_s: float, confirmation_s: float, clock=time.monotonic):
        for duration in (ttl_s, health_s, confirmation_s):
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
        self.sent_sequence: int | None = None
        self.stop_sent = self.stop_confirmed = self.released = False
        self._deadline = math.inf
        self._last = -math.inf
        self._stop = None
        self._sent_at = None
        self._previous = None
        self._managed = None

    def _preflight(self, verification):
        calibration = self.manifest.calibration
        if self.phase != "disabled" or not self.manifest.ready or calibration is None:
            raise AuthorityError("session not disabled or manifest still pending")
        if calibration["schema"] != CALIBRATION_SCHEMA or calibration["device_id"] != self.target:
            raise AuthorityError("calibration does not match the target")
        if any(item.get("verified") is not True
               for item in self.manifest.document["protection"].values()):
            raise AuthorityError("machine protection unverified")
        if not isinstance(verification, Verification) or not all(
                value is True for value in vars(verification).values()):
            raise AuthorityError("local authorization or field verification incomplete")
        limits = self.manifest.document["limits"]["slew"]
        if any(type(limits.get(name)) not in (int, float) or not math.isfinite(limits[name])
               or limits[name] <= 0 for name in self.manifest.document["joints"]["canonical_order"]):
            raise AuthorityError("missing or invalid per-joint slew limit")
        return calibration

    def acquire_and_arm(self, inspect_health: Callable[[], tuple[dict, Health]],
                        verification: Verification = _UNVERIFIED, *,
                        runner: Runner | None = None, sleep=time.sleep):
        """Acquire the project's writers locally, then inspect the newly cleared device.

        Authorization must cover this exact trusted profile, including every command.
        On success the lock stays with the sender through confirmed stop and restoration.
        An unconfirmed stop or loss of authority requires independent intervention.
        """
        self._preflight(verification)
        ownership = self.manifest.ownership
        if ownership is None or describe(self.manifest)["differences"]:
            raise AuthorityError("device handoff profile incomplete")
        if runner is None:
            runner = authority.run_command
        if not callable(inspect_health) or not callable(runner) or not callable(sleep):
            raise AuthorityError("invalid handoff callbacks")
        lock = authority.device_lock()
        seat = None
        try:
            seat = authority.acquire(ownership, runner, clock=self.clock, sleep=sleep)
            acquired = self.clock()
            inspection, health = inspect_health()
            captured = inspection.get("captured_at")
            if (type(captured) not in (int, float) or not isinstance(health, Health)
                    or type(health.stamp) not in (int, float) or not math.isfinite(acquired)
                    or captured < acquired or health.stamp < acquired):
                raise AuthorityError("inspection and health must follow takeover")
            self._managed = lock, runner, sleep
            self.arm(inspection, seat, health, verification)
        except BaseException as error:
            # Before binding there is no OMO sender. Once bound only a confirmed
            # physical stop permits restoring the previous controllers.
            if seat is None or seat.session is None:
                try:
                    if seat is not None:
                        report = authority.release(seat, ownership, runner, clock=self.clock, sleep=sleep)
                        if report.failed:
                            self._fault("handoff rollback failed: " + ", ".join(report.failed))
                            raise AuthorityError(self.reason) from error
                finally:
                    self._managed = None
                    lock.close()
            raise

    def arm(self, inspection, authority: Authority, health: Health,
            verification: Verification = _UNVERIFIED):
        """Bind an externally acquired authority. Its caller also owns restoration."""
        calibration = self._preflight(verification)
        if (not isinstance(authority, Authority) or authority.report is not None
                or authority.session is not None or authority.ownership != self.manifest.ownership):
            raise AuthorityError("missing, mismatched or already used authority")
        expected = describe(self.manifest)
        if (inspection.get("action") != "inspect" or inspection.get("graph_checked") is not True
                or inspection.get("differences") != [] or expected["differences"]
                or inspection.get("adapter") != self.manifest.document["adapter"]
                or inspection.get("calibration_version") != calibration.get("version")
                or len(inspection.get("endpoints", [])) != len(expected["endpoints"])):
            raise AuthorityError("live graph inspection did not pass")
        for ep, observed in zip(expected["endpoints"], inspection["endpoints"], strict=True):
            if (not observed.get("observed") or observed.get("writers")
                    or any(observed.get(k) != value for k, value in ep.items())):
                raise AuthorityError(f"inspection mismatch: {ep['role']}")
        measured = map_recording(self.manifest, self.target, inspection)[-1]
        gate = output_gate(self.manifest, measured)
        limits = self.manifest.document["limits"]["slew"]
        now = self.clock()
        captured = inspection.get("captured_at")
        if type(captured) not in (int, float) or not 0 <= now - captured < self.health_s:
            raise AuthorityError("stale or undated inspection")
        problem = self._problem(health, now)
        if problem or health.inputs_fresh is not True or health.control_connected is not True:
            raise AuthorityError(problem or "input state or controller unavailable")
        self._gate = replace(gate, generation=self.generation, session=self.session)
        self._slew = dict(limits)
        self._authority = authority
        authority.session = self.session
        self._last, self._health = now, health
        self._deadline = now + self.ttl
        self.phase = "armed"

    def _problem(self, health, now):
        if not math.isfinite(now) or now < self._last:
            return "invalid sender clock"
        if (not isinstance(health, Health) or type(health.stamp) not in (float, int)
                or not 0 <= now - health.stamp < self.health_s):
            return "sender health unknown or stale"
        if type(health.other_writers) is not int or health.other_writers != 0:
            return "single writer not confirmed"
        if health.takeover is not False:
            return "manual takeover or unknown owner"
        if health.device_ok is not True:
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
            self._request_stop("stale input")
        elif self._health.control_connected is not True:
            self._request_stop("control link lost")
        elif now >= self._deadline or (self.pending and now >= self.pending.expires_at):
            self._request_stop("command expired")

    def submit(self, frame: CommandFrame):
        self.tick()
        if self.phase not in ("armed", "active"):
            raise AuthorityError(f"cannot submit while {self.phase}")
        problem = check_frame(frame, self._gate, now=self._last)
        if problem:
            raise AuthorityError(problem)
        if frame.kind == STOP:
            self._request_stop("requested", frame)
            return
        if self.pending is not None:
            raise AuthorityError("previous send still unconfirmed")
        if not math.isfinite(frame.expires_at) or frame.expires_at > self._last + self.ttl:
            raise AuthorityError("command exceeds sender lifetime")
        if self._previous is not None:
            if frame.mode != self._previous.mode:
                raise AuthorityError("mode change requires a new session")
            previous = dict(self._previous.targets)
            field = "tau" if frame.mode == EFFORT else "q_des"
            elapsed = self._last - self._sent_at
            for name, value in frame.targets:
                change = abs(getattr(value, field) - getattr(previous[name], field))
                if change > self._slew[name] * elapsed:
                    raise AuthorityError(f"joint {name}: exceeds slew limit")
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
            deadline = min(self._deadline, self._health.stamp + self.health_s)
            try:
                item = mailbox.get(timeout=max(0, deadline - self.clock()))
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

    def confirm_sent(self, frame: CommandFrame):
        """Record a positive transport confirmation, never a mere proposal."""
        self.tick()
        if self.pending is None or frame != self.pending:
            raise AuthorityError("no matching send pending")
        self.pending = None
        self._sent_at = self._last
        if frame.kind == CONTROL:
            self._previous = frame
            self._gate = replace(self._gate, last_sequence=frame.sequence)
            self.phase, self.sent_sequence = "active", frame.sequence
            self._deadline = frame.expires_at
        else:
            self.stop_sent = True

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
        self._deadline = self._last + self.confirmation_s
        self.phase = "releasing"
        if self._managed is not None:
            lock, runner, sleep = self._managed
            self._managed = None
            try:
                # Budget the initial status, start, last poll and final recheck
                # of controllers that could have been displaced by later ones.
                ownership = self._authority.ownership
                count = len(self._authority.stopped)
                self._deadline += (count * ownership.release.timeout_s
                                   + (3 * count + max(0, count - 1)) * ownership.command_timeout_s)
                report = authority.release(self._authority, ownership, runner, clock=self.clock, sleep=sleep)
                self.confirm_release(ownership_returned=not report.failed)
            except BaseException:
                self._fault("ownership restoration failed")
                raise
            finally:
                lock.close()

    def confirm_release(self, *, ownership_returned: bool):
        self.tick()
        if self.phase != "releasing":
            raise AuthorityError("no release awaiting confirmation")
        report = self._authority.report
        if (ownership_returned is not True or report is None or report.failed
                or report.restored != self._authority.stopped[::-1]):
            self._fault("ownership restoration not confirmed")
            return
        self.phase, self.released = "released", True
