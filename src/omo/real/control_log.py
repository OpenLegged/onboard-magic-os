"""Bounded device timing history. No files, printing or CSV formatting while driving."""

from __future__ import annotations

import csv
import os
from collections import Counter, deque
from dataclasses import dataclass, fields
from pathlib import Path

from botlab.compat import SLOTS

from ..contract import _number
from .timing import NO_EXPIRY


@dataclass(**SLOTS)
class Step:
    step: int
    requested_at: float
    request_ms: float
    interval_ms: float | None
    late_ms: float
    age_ms: float
    budget_ms: float | None
    skew_ms: float | None = None
    previous_left_ms: float | None = None
    state: str = "waiting"
    to_worker_ms: float | None = None
    compute_ms: float | None = None
    cpu_ms: float | None = None
    inference_ms: float | None = None
    calls: int | None = None
    worker_done_ms: float | None = None
    from_worker_ms: float | None = None
    reply_ms: float | None = None
    wait_send_ms: float | None = None
    slot_wait_ms: float | None = None
    send_ms: float | None = None
    first_output_ms: float | None = None
    margin_ms: float | None = None
    output_deadline_ms: float | None = None
    writes: int = 0
    last_write: int | None = None
    max_send_ms: float | None = None
    max_write_gap_ms: float | None = None
    gap_late_ms: float | None = None
    gap_prepare_ms: float | None = None
    gap_publish_ms: float | None = None
    max_loop_gap_ms: float | None = None
    max_sample_ms: float | None = None
    max_map_ms: float | None = None
    max_prepare_ms: float | None = None
    max_pack_ms: float | None = None
    max_json_ms: float | None = None
    max_pipe_ms: float | None = None
    display_drops: int = 0
    q_des_clips: int = 0
    measurement_setup_ms: float | None = None

    def response(self, now, start, stats, state):
        # The worker shares the board's monotonic clock. No subtraction of
        # wall-clock, ROS epoch or browser timestamps across processes.
        self.state = state
        elapsed = (now - self.requested_at) * 1000
        if state != "unconsumed":
            self.reply_ms = elapsed
        for key in ("compute_ms", "cpu_ms", "inference_ms", "calls", "measurement_setup_ms"):
            value = stats.get(key)
            if _number(value):
                setattr(self, key, value)
        if _number(start) and self.requested_at <= start <= now:
            self.to_worker_ms = (start - self.requested_at) * 1000
            if self.compute_ms is not None:
                self.worker_done_ms = self.to_worker_ms + self.compute_ms
                if self.reply_ms is not None:
                    self.from_worker_ms = max(0., elapsed - self.worker_done_ms)

    def wrote(self, sequence, before, after, output_deadline):
        cost = (after - before) * 1000
        if self.writes == 0:
            self.state = "sent"
            self.send_ms = cost
            self.first_output_ms = (after - self.requested_at) * 1000
            if self.budget_ms is not None:
                self.margin_ms = self.budget_ms - self.first_output_ms
            if output_deadline is not None:
                self.output_deadline_ms = self.request_ms + (output_deadline - self.requested_at) * 1000
            self.wait_send_ms = (before - self.requested_at) * 1000 - (self.reply_ms or 0.)
        self.max_send_ms = max(self.max_send_ms or 0., cost)
        self.last_write = sequence
        self.writes += 1


class ControlLog:
    """Keep one row per project step, independent of display drops and repeated writes."""

    def __init__(self, capacity=8192):
        self.rows = deque(maxlen=capacity)
        self._clips = Counter()
        self.count = 0
        self.current = self.ready = self.active = None
        self.first: Step | None = None
        self._loop = None
        self._map_ms = None
        self._sample_ms = 0.
        self._gap_ms = 0.

    def mapped(self, start, end, *, new_request):
        duration = (end - start) * 1000
        if new_request:
            self._map_ms = duration
        elif self.current is not None:
            self.current.max_map_ms = max(self.current.max_map_ms or 0., duration)

    def sample(self, start, end, *, new_request=False):
        self._sample_ms = (end - start) * 1000
        self._gap_ms = (start - self._loop) * 1000 if self._loop is not None else 0.
        self._loop = start
        if not new_request and self.current is not None:
            self.current.max_sample_ms = max(self.current.max_sample_ms, self._sample_ms)
            self.current.max_loop_gap_ms = max(self.current.max_loop_gap_ms, self._gap_ms)

    def request(self, now, due, age, budget):
        origin = now if self.first is None else self.first.requested_at
        interval = (now - self.current.requested_at) * 1000 if self.current else None
        self.count += 1
        active = self.active
        previous = (active.output_deadline_ms - (now - origin) * 1000
                    if active and active.output_deadline_ms is not None else None)
        self.current = Step(self.count, now, (now - origin) * 1000, interval,
                            max(0., now - due) * 1000, age * 1000, budget * 1000 if budget is not None else None,
                            previous_left_ms=previous,
                            max_sample_ms=self._sample_ms, max_loop_gap_ms=self._gap_ms, max_map_ms=self._map_ms)
        # Keep the original receipt even after the bounded history wraps.
        if self.first is None:
            self.first = self.current
        self._map_ms = None
        self.rows.append(self.current)
        return self.current

    def record_clips(self, names):
        """Count once on receipt, regardless of subsequent writes or eviction."""
        self.current.q_des_clips = len(names)
        self._clips.update(names)

    def sine_result(self, start, now, due, age, expires):
        row = self.request(start, due or start, age, None if expires == NO_EXPIRY else expires - start)
        # Sine has no worker process.
        row.response(now, None, {"compute_ms": (now - start) * 1000}, "received")
        self.ready = row

    def save(self, generation: int):
        """Run only after closing the device port. Never log observations or targets."""
        if not self.rows:
            return None
        path = Path(f"{generation:d}.timing.csv")
        names = [f.name for f in fields(Step) if f.name != "requested_at"]
        with open(path, "x", newline="", encoding="utf-8",
                  opener=lambda p, flags: os.open(p, flags, 0o600)) as out:
            writer = csv.writer(out)
            writer.writerow(names)
            for row in self.rows:
                writer.writerow(round(v, 4) if isinstance(v, float) else v
                                for v in (getattr(row, name) for name in names))
        last = self.current
        return dict(file=path.name, steps=self.count, saved=len(self.rows),
                    last_sent=self.active.step if self.active else None,
                    last_write=self.active.last_write if self.active else None,
                    last_step=last.step, state=last.state,
                    **({"q_des_clips": dict(self._clips)} if self._clips else {}),
                    **{k: round(v, 3) for k in ("previous_left_ms", "compute_ms", "worker_done_ms",
                                                "reply_ms", "first_output_ms")
                       if (v := getattr(last, k)) is not None})
