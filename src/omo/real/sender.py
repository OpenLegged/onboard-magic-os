"""A serialized local sender tick with caller-owned scheduling and ports.

The caller owns shutdown of the local output path, a monotonic timer and
bounded synchronous callbacks. No controller, ownership or transport starts here.
"""

from __future__ import annotations

import math
from dataclasses import replace

from botlab.compat import ulp, zip

from .. import _clock as time
from .._errors import AdapterError, AuthorityError
from ..contract import STOP, CommandFrame, _malformed, _number
from .commands import _time, encode_command
from .conditioning import Conditioner, limit_drive_effort
from .samples import map_recording, sample_times
from .supervisor import Health, Supervisor
from .timing import deadline_error


def latest_sample(manifest, target, recording, stamp):
    """Read the latest pair, source stamps and age of its older sensor in seconds."""
    io = manifest.document["io"]
    state = map_recording(manifest, target, recording)[-1]
    sample = recording["samples"][-1]
    # map_recording checks age at reception. Recheck both sources at the
    # current ROS time since several command ticks may use the same pair.
    stamp = _time(stamp, "stamp")
    now = time.monotonic() if manifest.receipt_clock else stamp["sec"] + stamp["nanosec"] * 1e-9
    stamps = sample_times(manifest, sample)
    oldest = min(stamps)
    age_s = now - oldest
    if now < sample["received_s"]:
        raise AdapterError("future measurement at current tick")
    maximum = io["freshness"]["max_age_s"]
    if maximum and age_s > maximum:
        raise AdapterError(deadline_error("stale measurement at current tick", oldest, now, oldest + maximum))
    return state, sample["joint_state"], stamps, age_s


def measurement_time(manifest, stamps, age_s, sampled_at):
    """Oldest input on the sender clock. ROS age is relative to the supplied clock reading."""
    return min(stamps) if manifest.receipt_clock else sampled_at - age_s


def measurement_deadline(manifest, measured):
    """A zero age limit disables only the observation deadline."""
    maximum = manifest.document["io"]["freshness"]["max_age_s"]
    return measured + maximum if maximum else math.inf


def _limiter(manifest):
    if "conditioning" not in manifest.document:
        return None
    # The policy owns both the transition and the gravity reference index.
    # A command tick may only narrow its result using the current joint state.
    doc = dict(manifest.document)
    spec = dict(doc.pop("conditioning", {}))
    spec.pop("transition", None)
    spec.pop("gravity_guard", None)
    if not spec:
        return None
    doc["conditioning"] = spec
    return Conditioner(replace(manifest, document=doc))


class Sender:
    """One armed session. Call tick at period_s even if the policy is silent.

    Supply send(frame, values) or a port that encodes and checks its own
    sensor snapshot in send_checked(frame). Both must honor frame.expires_at
    through publication. The stop callback must complete the project handoff
    or confirm a standalone transport write. No retries.
    """

    def __init__(self, guard: Supervisor, *, send=None, stop, send_checked=None):
        if not isinstance(guard, Supervisor) or guard.phase != "armed" or guard.pending is not None:
            raise AuthorityError("sender requires an armed, idle supervisor")
        if ((send is None) == (send_checked is None) or not callable(stop)
                or not callable(send_checked if send is None else send)):
            raise AdapterError("sender requires one command port and a stop callback")
        hz = guard.manifest.document["io"]["rates"].get("command_hz")
        if not _number(hz) or hz <= 0 or not _number(1 / hz):
            raise AdapterError("sender requires a positive finite io.rates.command_hz")
        self.guard, self.period_s = guard, 1 / hz
        self._send, self._send_checked, self._stop = send, send_checked, stop
        self._prepared = None
        self._limiter = _limiter(guard.manifest)
        self._held = self._requested_at = self._start = self._stamps = None
        self._applied_sequence = None

    def delegate(self, port, mode, lease, log, *, per_write=False, duration_s=None):
        """A synchronous producer can refresh drive limits at every native slot."""
        control = self.guard.manifest.control
        conditioning = self.guard.manifest.document.get("conditioning") or {}
        repeat = "torque_speed" not in conditioning and not (mode == "effort" and control and control.torque_speed)
        if not self.guard.manifest.live_mode or not hasattr(type(port), "start_stream"):
            return None
        if not repeat and not per_write:
            return None
        return port.start_stream(lease, log, mode=mode, duration_s=duration_s, repeat=repeat)

    def limit(self, frame, state):
        if self._limiter is not None:
            return self._limiter.limit(frame, state)
        return limit_drive_effort(self.guard.manifest, frame, state)

    @property
    def next_due(self) -> float | None:
        """Absolute start of the next command slot, once a first target is available."""
        if self._start is None:
            return None
        return self._start + (self.guard.sent_sequence or 0) * self.period_s

    def read_sample(self, recording, stamp, *, sampled_at=None):
        """Share this read-only snapshot with the next tick, exactly once."""
        self._prepared = None
        start = self.guard.clock() if sampled_at is None else sampled_at
        sample = latest_sample(self.guard.manifest, self.guard.target, recording, stamp)
        self._prepared = sample, recording, stamp.copy(), start
        return sample

    def _sample_start(self, prepared, sample, recording, stamp):
        if (prepared is None or prepared[0] is not sample or prepared[1] is not recording
                or prepared[2] != _time(stamp, "stamp")):
            raise AdapterError("sender sample does not match the current read")
        state, raw, stamps, _ = sample
        try:
            source = recording["samples"][-1]
            if (source["joint_state"] is not raw or state.target_id != self.guard.target
                    or recording["device_id"] != self.guard.target or state.stamp != stamps[0]
                    or stamps != sample_times(self.guard.manifest, source)):
                raise AdapterError("sender measurement changed since read")
        except (KeyError, IndexError, TypeError, ValueError) as error:
            raise AdapterError("invalid sender measurement after read") from error
        return prepared[3]

    def _send_stop(self, *, cause=None):
        guard = self.guard
        self._held = None
        frame = guard.pending
        if guard.phase != "stopping" or frame is None:
            return
        # The stop callback may itself change the supervisor's reason.
        reason = str(cause) if cause is not None else guard.reason
        try:
            dispatched = self._stop(frame)
            if guard.phase == "fault":
                return
            if guard.phase in ("releasing", "released"):
                # A ROS lifecycle handoff has already consumed this STOP.
                return frame
            if dispatched is not True:
                raise AuthorityError("stop write not confirmed")
            guard.confirm_sent(frame)
            return frame
        except Exception as error:
            if reason and reason not in ("requested", "completed", "sender interrupted"):
                guard._fault(f"{reason}. Stop failed: {error}")
                raise AuthorityError(guard.reason) from error
            guard._fault(f"stop failed: {error}")
            raise

    def tick(self, health: Health | None = None, *, recording=None, stamp=None, sample=None,
             frame: CommandFrame | None = None, requested_at: float | None = None) -> CommandFrame | None:
        """Pass a frame only for a new policy result, bound to this session.

        recording holds the latest raw pair. stamp is the current ROS time
        {sec, nanosec}. Optional sample must be this sender's read_sample result
        for the same recording and stamp. requested_at is the original policy
        request time on the supervisor clock, even if this result arrived later.
        Returns the confirmed write, or None when no write was due or allowed.
        """
        guard = self.guard
        prepared, self._prepared = self._prepared, None
        guard.tick(health)
        if guard.phase not in ("armed", "active"):
            return self._send_stop()
        try:
            now = guard.clock()
            if frame is not None:
                if problem := _malformed(frame):
                    raise AuthorityError(problem)
                if frame.kind == STOP:
                    guard.submit(frame)
                    return self._send_stop()
                if (frame.target_id, frame.generation, frame.session) != (guard.target, guard.generation, guard.session):
                    raise AuthorityError("policy target, generation or session mismatch")
                if self._held and frame.sequence <= self._held.sequence:
                    raise AuthorityError("old policy sequence")
                if requested_at is not None and (not _number(requested_at) or requested_at > now):
                    raise AuthorityError("invalid policy request time")
                if now >= frame.expires_at:
                    raise AuthorityError(deadline_error("policy expired before send", requested_at,
                                                        now, frame.expires_at))
                # The live worker starts the delivery TTL once it has computed
                # a target. The request timestamp is only for diagnostics here.
                origin = now if requested_at is None or guard.manifest.live_mode == "policy" else requested_at
                if frame.expires_at > origin + guard.ttl:
                    duration = frame.expires_at - origin
                    raise AuthorityError(f"policy lifetime too long ({duration * 1000:.3f} ms, "
                                         f"limit {guard.ttl * 1000:.3f} ms, "
                                         f"excess {(duration - guard.ttl) * 1000:.3f} ms)")
                self._held = replace(frame, targets=tuple((name, target) for name, target in frame.targets))
                self._requested_at = requested_at
            if self._held is None:
                return
            index = guard.sent_sequence or 0
            if self._start is None:
                self._start = now
            due = self.next_due
            if now + 2 * ulp(due) < due:
                return
            if now >= due + self.period_s:
                # Skip missed slots without bursting through stale commands.
                self._start = now - index * self.period_s
            if sample is None:
                started = now
                sample = latest_sample(guard.manifest, guard.target, recording, stamp)
            else:
                started = self._sample_start(prepared, sample, recording, stamp)
            state, raw, stamps, age_s = sample
            if self._stamps and any(a < b for a, b in zip(stamps, self._stamps, strict=True)):
                raise AdapterError("out-of-order sender measurement")
            self._stamps = stamps
            # Until first publish the proposal's own expiry is binding. Every
            # repeat uses the same output deadline and the current measurement.
            limited = self.limit(self._held, state)
            repeat = self._held.sequence == self._applied_sequence
            # Disabling the target timer never grants an unlimited write. Each
            # individual re-publication must still use current inputs and a finite TTL.
            deadline = limited.expires_at
            if repeat:
                deadline = min(guard.output_deadline or math.inf, now + guard.ttl)
            command = replace(limited, sequence=index + 1, expires_at=deadline)
            guard.submit(command, retransmission=repeat, requested_at=now if repeat else self._requested_at)
            if self._send_checked is None:
                values = encode_command(guard.manifest, command, joint_state=raw,
                                        stamp=stamp, sequence=command.sequence)
            guard.tick()
            if guard.pending is not command:
                return self._send_stop()
            measured = measurement_time(guard.manifest, stamps, age_s, started)
            deadline = measurement_deadline(guard.manifest, measured)
            now = guard.clock()
            if now < measured:
                raise AdapterError("future measurement before send")
            if now > deadline:
                raise AdapterError(deadline_error("measurement expired before send", measured, now, deadline))
            sent = self._send_checked(command) if self._send_checked is not None else self._send(command, values)
            if sent is not True:
                raise AuthorityError("command write not confirmed")
            guard.confirm_sent(command)
            self._applied_sequence = self._held.sequence
            return command
        except Exception as error:
            # Recheck ownership before asking for even a STOP write.
            guard.tick()
            if guard.phase in ("armed", "active"):
                guard._request_stop(str(error))
            self._send_stop(cause=error)
            raise
