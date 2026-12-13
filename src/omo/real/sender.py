"""A serialized local sender tick with caller-owned scheduling and ports.

The caller owns an independently verified stop path, a monotonic timer and
bounded synchronous callbacks. No controller, ownership or transport starts here.
"""

from __future__ import annotations

import math
from dataclasses import replace

from .._errors import AdapterError, AuthorityError
from ..contract import STOP, CommandFrame, _malformed, _number
from .commands import _time, encode_command
from .conditioning import Conditioner, limit_drive_effort
from .graph import INPUTS
from .samples import _timestamp, map_recording
from .supervisor import Health, Supervisor


def latest_sample(manifest, target, recording, stamp):
    """Read the latest pair, source stamps and age of its older sensor in seconds."""
    io = manifest.document["io"]
    state = map_recording(manifest, target, recording)[-1]
    sample = recording["samples"][-1]
    # map_recording checks age at reception. Recheck both sources at the
    # current ROS time since several command ticks may use the same pair.
    stamp = _time(stamp, "stamp")
    now = stamp["sec"] + stamp["nanosec"] * 1e-9
    stamps = tuple(_timestamp(sample[role], io[role]["fields"]) for role in INPUTS)
    age_s = now - min(stamps)
    if now < sample["received_s"] or age_s > io["freshness"]["max_age_s"]:
        raise AdapterError("stale or future measurement at current tick")
    return state, sample["joint_state"], stamps, age_s


def _limiter(manifest):
    if "conditioning" not in manifest.document:
        return None
    # The policy owns both the transition and the gravity reference index.
    # A command tick may only narrow its result using the current joint state.
    doc = dict(manifest.document)
    spec = dict(doc.pop("conditioning", {}))
    spec.pop("transition", None)
    spec.pop("gravity_guard", None)
    if spec:
        doc["conditioning"] = spec
    return Conditioner(replace(manifest, document=doc))


class Sender:
    """One armed session. Call tick at period_s even if the policy is silent.

    send(frame, values) must honor frame.expires_at on the supervisor clock.
    It and stop(stop_frame) return True only on a confirmed write. The caller
    separately supplies evidence to Supervisor.confirm_stop and confirm_release.
    A fault requires independent intervention. No failed write is retried.
    """

    def __init__(self, guard: Supervisor, *, send, stop):
        if not isinstance(guard, Supervisor) or guard.phase != "armed" or guard.pending is not None:
            raise AuthorityError("sender requires an armed, idle supervisor")
        if not callable(send) or not callable(stop):
            raise AdapterError("sender requires a command port and an independent stop port")
        hz = guard.manifest.document["io"]["rates"].get("command_hz")
        if not _number(hz) or hz <= 0 or not _number(1 / hz):
            raise AdapterError("sender requires a positive finite io.rates.command_hz")
        self.guard, self.period_s = guard, 1 / hz
        self._send, self._stop = send, stop
        self._limiter = _limiter(guard.manifest)
        self._held = self._start = self._stamps = None

    def _send_stop(self):
        guard = self.guard
        self._held = None
        frame = guard.pending
        if guard.phase != "stopping" or frame is None:
            return
        try:
            if self._stop(frame) is not True:
                raise AuthorityError("stop write not confirmed")
            guard.confirm_sent(frame)
            return frame
        except Exception as error:
            guard._fault(f"independent stop failed: {error}")
            raise

    def tick(self, health: Health | None = None, *, recording=None, stamp=None,
             frame: CommandFrame | None = None) -> CommandFrame | None:
        """Pass a frame only for a new policy result, bound to this session.

        recording holds the latest raw pair. stamp is the current ROS time
        {sec, nanosec}. Deadlines and scheduling use the supervisor clock.
        Returns the confirmed write, or None when no write was due or allowed.
        """
        guard = self.guard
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
                if not now < frame.expires_at <= now + guard.ttl:
                    raise AuthorityError("invalid policy lifetime")
                self._held = replace(frame, targets=tuple((name, target) for name, target in frame.targets))
            if self._held is None:
                return
            index = guard.sent_sequence or 0
            if self._start is None:
                self._start = now
            due = self._start + index * self.period_s
            if now + 2 * math.ulp(due) < due:
                return
            if now >= due + self.period_s:
                # Skip missed slots without bursting through stale commands.
                self._start = now - index * self.period_s
            state, raw, stamps, age_s = latest_sample(guard.manifest, guard.target, recording, stamp)
            if self._stamps and any(a < b for a, b in zip(stamps, self._stamps, strict=True)):
                raise AdapterError("out-of-order sender measurement")
            self._stamps = stamps
            # Re-sample the port, not the policy. Keep the original deadline.
            limited = (self._limiter.limit(self._held, state) if self._limiter is not None
                       else limit_drive_effort(guard.manifest, self._held, state))
            command = replace(limited, sequence=index + 1)
            guard.submit(command)
            values = encode_command(guard.manifest, command, joint_state=raw,
                                    stamp=stamp, sequence=command.sequence)
            guard.tick()
            if guard.pending is not command:
                return self._send_stop()
            if age_s + (guard.clock() - now) > guard.manifest.document["io"]["freshness"]["max_age_s"]:
                raise AdapterError("measurement expired before send")
            if self._send(command, values) is not True:
                raise AuthorityError("command write not confirmed")
            guard.confirm_sent(command)
            return command
        except Exception as error:
            # Recheck ownership before asking for even a STOP write.
            guard.tick()
            if guard.phase in ("armed", "active"):
                guard._request_stop(str(error))
            self._send_stop()
            raise
