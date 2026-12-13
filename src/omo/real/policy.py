"""One measured policy instance. The independent sender owns all device writes."""

from __future__ import annotations

import math
from dataclasses import replace

from .._errors import AdapterError, AuthorityError
from ..adapter import load_manifest
from ..contract import STOP, CommandFrame
from ..replay import ReplayController
from .commands import _mapping
from .sender import latest_sample
from .supervisor import Supervisor


class DevicePolicy:
    """Prepare a trusted project before takeover and bind once after local verification.

    The caller passes the latest pair and its current ROS clock. The policy and
    sender share a monotonic clock. The sender must keep ticking independently
    even when policy inference stalls. No code here acquires a device.
    """

    def __init__(self, project):
        manifest = load_manifest(project)
        if not manifest.ready:
            raise AdapterError("device profile still pending: " + ", ".join(manifest.pending))
        io = manifest.document["io"]
        if not io["rates"].get("command_hz"):
            raise AdapterError("missing io.rates.command_hz")
        self.controller = ReplayController(project, manifest=manifest)
        try:
            mode = self.controller.project.output.mode
            if mode not in manifest.document["capabilities"]["command_modes"]:
                raise AdapterError("unsupported controller output mode")
            if not {"fields", "units"} <= io["joint_command"].keys():
                raise AdapterError("missing joint command fields or units")
            _mapping(io["joint_command"], mode)
        except BaseException:
            self.controller.close()
            raise
        self.period_s = 1 / self.controller.control_hz
        self._guard = self._stamps = self._start = None
        self._count = 0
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
        self.reason = reason
        guard = self._guard
        return CommandFrame(guard.target, guard.generation, guard.session, "omo", "policy",
                            self._count, math.inf, STOP, "", ())

    def tick(self, recording, *, stamp):
        """Return a new proposal, None between deadlines, or a terminal STOP."""
        guard = self._guard
        if guard is None or guard.phase not in ("armed", "active") or self.reason is not None:
            raise AuthorityError("inactive device policy")
        now = guard.clock()
        if self._start is None:
            self._start = now
        due = self._start + self._count * self.period_s
        if not math.isfinite(now) or now < self._start:
            return self.stop("invalid policy clock")
        if now + 2 * math.ulp(due) < due:
            return None
        if now >= due + self.period_s:
            return self.stop("missed a policy period")
        if self.controller.project.completed:
            return self.stop("completed")
        try:
            profile = self.controller.manifest
            state, _, stamps, age = latest_sample(profile, guard.target, recording, stamp)
            if self._stamps and any(t <= prev for t, prev in zip(stamps, self._stamps, strict=True)):
                return self.stop("policy requires new joint and IMU samples")
            remaining = profile.document["io"]["freshness"]["max_age_s"] - age
            expires = now + min(guard.ttl, 2 * self.period_s, remaining)
            state = replace(state, generation=guard.generation, sequence=self._count + 1)
            proposal = self.controller.compute(state)
            end = guard.clock()
            if not now <= end < expires:
                return self.stop("inference exceeded the measurement or command lifetime")
            self._stamps = stamps
            self._count += 1
            return replace(proposal, session=guard.session, expires_at=expires)
        except Exception as exc:
            return self.stop(f"policy failed: {exc}")

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.controller.close()
