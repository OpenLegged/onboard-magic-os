"""Board startup and deadline diagnostics using the same monotonic clock."""
from __future__ import annotations

import sys
from contextlib import contextmanager

from .. import _clock as time


class StartupTiming:
    """Board-only monotonic timings. Keep no command arguments or telemetry."""

    def __init__(self, options):
        now = time.monotonic()
        self.launch = options.get("launch_at", now)
        self.start = options.get("start_at", self.launch)
        self.phases = {"prepare": self.launch - self.start, "host": now - self.launch}
        self.windows = {}
        self.commands = []
        self.failed = self.armed_at = None

    @contextmanager
    def phase(self, name):
        before = time.monotonic()
        try:
            yield
        except BaseException:
            if self.failed is None:
                self.failed = name
            raise
        finally:
            end = time.monotonic()
            self.phases[name] = end - before
            if name in ("policy", "ros"):
                self.windows[name] = before, end
            if name == "handoff" and not self.failed:
                self.armed_at = end

    def time_commands(self, runner):
        def run(argv, timeout):
            before = time.monotonic()
            try:
                return runner(argv, timeout)
            finally:
                self.commands.append(time.monotonic() - before)
        return run

    def report(self, first):
        def ms(seconds):
            return round(seconds * 1000, 4)

        result = {
            "phases_ms": {key: ms(value) for key, value in self.phases.items()},
            "on_start_ms": [ms(value) for value in self.commands],
        }
        if "policy" in self.windows and "ros" in self.windows:
            a, b = self.windows["policy"]
            c, d = self.windows["ros"]
            result["policy_ros_overlap_ms"] = ms(max(0., min(b, d) - max(a, c)))
        if self.failed:
            result["failed_phase"] = self.failed
        if first is not None:
            result["to_first_request_ms"] = ms(first.requested_at - self.start)
            if self.armed_at is not None:
                result["armed_to_first_request_ms"] = ms(first.requested_at - self.armed_at)
            if first.first_output_ms is not None:
                published = first.requested_at + first.first_output_ms / 1000
                result["first_request_to_publish_ms"] = round(first.first_output_ms, 4)
                result["to_first_publish_ms"] = ms(published - self.start)
                result["launch_to_first_publish_ms"] = ms(published - self.launch)
        return result


# Both the binary worker protocol and CommandFrame require finite seconds.
# Reserve the largest finite value for commands without a delivery timeout.
NO_EXPIRY = sys.float_info.max
# Bounded shutdown still requires recent feedback when driving has no timers.
DAMPING_TIMEOUT_S = .05


def command_deadline(now: float, ttl: float | None) -> float:
    return now + ttl if ttl is not None else NO_EXPIRY


def deadline_error(reason: str, started: float | None, now: float, deadline: float) -> str:
    overdue = f"overdue {(now - deadline) * 1000:.3f} ms"
    if started is None:
        return f"{reason} ({overdue})"
    return (f"{reason} (elapsed {(now - started) * 1000:.3f} ms, "
            f"limit {(deadline - started) * 1000:.3f} ms, {overdue})")


def topic_timeout(receipts, now, limit, reason="sender health stale"):
    """Physical subscriptions advance independently of the chosen observation."""
    for topic, received in receipts:
        if not 0 < received <= now:
            return f"{topic}: missing or future ROS feedback"
        if limit is not None and now >= received + limit:
            return deadline_error(f"{reason} on {topic}", received, now, received + limit)
    return None
