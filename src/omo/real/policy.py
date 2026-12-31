"""One measured policy instance. The independent sender owns all device writes."""

from __future__ import annotations

import math
from dataclasses import replace

from botlab.compat import ulp, zip

from .._errors import AdapterError, AuthorityError
from ..adapter import load_manifest
from ..contract import STOP, CommandFrame
from ..replay import ReplayController
from .commands import _command_mapping
from .sender import latest_sample
from .supervisor import Supervisor
from .timing import command_deadline, deadline_error


class DevicePolicy:
    """Prepare a trusted project before takeover and bind once after local verification.

    The caller passes the latest pair and its current ROS clock. The policy and
    sender share a monotonic clock. The sender must keep ticking independently
    even when policy inference stalls. No code here acquires a device.
    """

    def __init__(self, project, *, live=False, prepared=None):
        manifest = load_manifest(project)
        if live:
            # The computation worker consumes measurements only. The sender owns ROS.
            manifest = manifest.for_live((manifest.calibration or {}).get("device_id"))
        if manifest.output_pending:
            raise AdapterError("device profile still pending: " + ", ".join(manifest.output_pending))
        io = manifest.document["io"]
        if not io["rates"].get("command_hz"):
            raise AdapterError("missing io.rates.command_hz")
        self.controller = ReplayController(project, manifest=manifest, prepared=prepared)
        try:
            mode = self.controller.project.output.mode
            if mode not in manifest.controller_modes:
                raise AdapterError("unsupported controller output mode")
            if "fields" not in (io["joint_command"] or {}):
                raise AdapterError("missing joint command fields or units")
            _command_mapping(manifest.document)
        except BaseException:
            self.controller.close()
            raise
        self.period_s = 1 / self.controller.control_hz
        self._guard = self._stamps = self._start = None
        self._count = 0
        self.motion_request = None
        self.motion_status = None
        self.reason = None

    def bind(self, guard: Supervisor):
        if (self._guard is not None or not isinstance(guard, Supervisor)
                or guard.phase != "armed" or guard.pending is not None
                or guard.manifest.control != self.controller.manifest.control
                or guard.manifest.document != self.controller.manifest.document):
            raise AuthorityError("policy requires its own armed supervisor and matching project")
        self._guard = guard

    def stop(self, reason="requested"):
        if self._guard is None:
            raise AuthorityError("unbound device policy")
        return self._stop(self._guard, reason)

    def _stop(self, guard, reason):
        self.reason = reason
        return CommandFrame(guard.target, guard.generation, guard.session, "omo", "policy",
                            self._count, math.inf, STOP, "", ())

    def tick(self, recording, *, stamp):
        """Return a new proposal, None between deadlines, or a terminal STOP."""
        guard = self._guard
        if guard is None or guard.phase not in ("armed", "active") or self.reason is not None:
            raise AuthorityError("inactive device policy")
        return self._propose(guard, recording, stamp)

    def _propose(self, guard, recording, stamp, *, requested_at=None, measured=None):
        """The live sender already checked and mapped this snapshot before dispatch."""
        now = guard.clock()
        if requested_at is None:
            requested_at = now
        if not math.isfinite(now) or not math.isfinite(requested_at) or requested_at > now:
            return self._stop(guard, "invalid policy clock")
        profile = self.controller.manifest
        live = profile.live_mode == "policy"
        # PolicyLink is the sole scheduler of live requests. A delayed step
        # must not be rejected by a second clock in the worker.
        if not live:
            if self._start is None:
                self._start = requested_at
            due = self._start + self._count * self.period_s
            if requested_at < self._start:
                return self._stop(guard, "invalid policy clock")
            if requested_at + 2 * ulp(due) < due:
                return None
            if requested_at >= due + self.period_s:
                return self._stop(guard, deadline_error("missed a policy period", due, requested_at, due + self.period_s))
        if self.controller.project.completed:
            return self._stop(guard, "completed")
        try:
            if measured is None:
                state, _, stamps, age = latest_sample(profile, guard.target, recording, stamp)
            else:
                state, stamps, age = measured
            # The live receiver may reuse the last aligned pair without
            # advancing either timestamp. Offline replay still requires progress.
            if self._stamps and any(t < prev or (t == prev and not live)
                                    for t, prev in zip(stamps, self._stamps, strict=True)):
                return self._stop(guard, "policy requires new joint and IMU samples")
            state = replace(state, generation=guard.generation, sequence=self._count + 1)
            switch = self.controller.transition
            if switch is None:
                proposal = self.controller.compute(state)
            else:
                params = switch.begin(state, self._count + 1, self.motion_request, now)
                proposal = self.controller.compute(state, parameters=params)
                self.motion_status = switch.accepted(proposal, self.controller.project.last_result.metrics)
            end = guard.clock()
            if not math.isfinite(end) or end < now:
                return self._stop(guard, "invalid policy clock")
            # There is no live command to deliver until compute() returns.
            expires = (command_deadline(end, guard.ttl) if live else
                       min(command_deadline(requested_at, guard.ttl), requested_at + 2 * self.period_s))
            if end >= expires:
                return self._stop(guard, deadline_error("policy exceeded command lifetime", requested_at, end, expires))
            self._stamps = stamps
            self._count += 1
            return replace(proposal, session=guard.session, expires_at=expires)
        except Exception as exc:
            return self._stop(guard, f"policy failed: {exc}")

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.controller.close()
