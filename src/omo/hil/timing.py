"""Board-side HIL timings. The relay records only numbers, never project payloads."""

from __future__ import annotations

import csv
import os
from collections import deque
from dataclasses import dataclass, fields
from itertools import islice
from operator import attrgetter

from botlab.compat import SLOTS

from ..contract import ACTIVE
from ..timings import Spread


@dataclass(**SLOTS)
class Step:
    step: int
    generation: int
    sequence: int
    sim_s: float
    dispatch_ms: float
    target_ms: float
    state_to_command_ms: float | None
    compute_ms: float | None
    inference_ms: float | None
    calls: int | None
    receipt_ms: float | None = None
    state_wait_ms: float | None = None
    period_ms: float | None = None
    paused: bool = False
    status: str = "pending"
    send_ms: float | None = None


#: A row's values as a plain tuple. ``astuple`` copies each value deeply, which the control thread cannot afford.
as_row = attrgetter(*(field.name for field in fields(Step)))


def summary(rows):
    """Only completed, unpaused samples from this window contribute to rates."""
    active = [r for r in rows if r.status == "completed" and not r.paused]
    periods = [r for r in active if r.period_ms is not None]
    elapsed = sum(r.period_ms for r in periods)
    target = sum(r.target_ms for r in periods)
    result = dict(
        samples=len(active),
        paused=sum(r.paused for r in rows),
        incomplete=sum(r.status != "completed" for r in rows),
        target_hz=round(1000 * len(periods) / target, 3) if target else None,
        actual_hz=round(1000 * len(periods) / elapsed, 3) if elapsed else None,
        realtime_factor=round(target / elapsed, 4) if elapsed else None,
        compute_overruns=sum(r.compute_ms is not None and r.compute_ms > r.target_ms for r in active),
    )
    for key in ("compute_ms", "inference_ms", "state_to_command_ms", "receipt_ms", "state_wait_ms", "period_ms",
                "send_ms"):
        spread = Spread.of([v for r in active if (key != "inference_ms" or r.calls)
                            and (v := getattr(r, key)) is not None])
        if spread.count:
            result[key] = dict(count=spread.count, median=round(spread.median, 4),
                               p99=round(spread.p99, 4), max=round(spread.worst, 4))
    return result


class HilTiming:
    """One row per forwarded control — in realtime per computed one, as a repeat of the
    same target is no step. Mutations run under WebSimulation's lock."""

    def __init__(self, capacity=8192):
        self.rows = deque(maxlen=capacity)
        self.count = 0
        self._current = None
        self._state_at = None

    def interrupt(self, reason):
        if self._current is not None:
            self._current.status = reason
            self._current = None
        if reason != "superseded":
            # A reset, a fault or an end breaks the run of states; a control that went out
            # over a row still pending does not, and the next row is measured from the same one.
            self._state_at = None

    def command(self, frame, state, period, telemetry, now):
        if self._current is not None:
            self.interrupt("superseded")
        if not self.count:
            self._origin = now
        self.count += 1
        self._sent_at = now
        values = telemetry or {}
        # telemetry.receipt_ms belongs to the previous command.
        self._current = Step(
            self.count, frame.generation, frame.sequence, state.stamp, (now - self._origin) * 1000, period * 1000,
            (now - self._state_at) * 1000 if self._state_at is not None else None,
            values.get("compute_ms"), values.get("inference_ms"), values.get("calls"),
        )
        self.rows.append(self._current)

    def sent(self, now: float) -> None:
        # The control is on the wire. Encoding, sealing and the socket were the board's own cost,
        # kept in send_ms; from here the receipt and state waits measure the round trip alone.
        row = self._current
        if row is not None and row.send_ms is None:
            row.send_ms = (now - self._sent_at) * 1000
            self._sent_at = now

    def receipt(self, accepted, now, *, sequence=None):
        # The relay has already checked the full address, sequence and stamp.
        row = self._current
        if row is None or (sequence is not None and row.sequence != sequence):
            return
        row.receipt_ms = (now - self._sent_at) * 1000
        if not accepted:
            self.interrupt("refused")
        elif row.state_wait_ms is not None:
            row.status = "completed"
            self._current = None

    def observe(self, state, now, *, advanced, realtime=False):
        row = self._current
        if not advanced:
            # WebSimulation already rejects sessions other than the current one or None.
            if (row is not None and state.paused and state.status == ACTIVE and state.session is not None
                    and (realtime or state.sequence == row.sequence - 1)):
                row.paused = True
            return
        # STATE can reach the relay before RECEIPT. Both waits start at send. In realtime the
        # page counts states and commands apart: the first state to arrive after the send is
        # the one that answers the control, whatever its sequence. One held from before it is not.
        answered = (row is not None and row.state_wait_ms is None and now >= self._sent_at) if realtime else (
            row is not None and (state.generation, state.sequence) == (row.generation, row.sequence))
        if answered:
            row.state_wait_ms = (now - self._sent_at) * 1000
            if self._state_at is not None:
                row.period_ms = (now - self._state_at) * 1000
            if row.receipt_ms is not None:
                row.status = "completed"
                self._current = None
        self._state_at = now

    def export(self) -> dict:
        """The recording as plain values, for the service when the controller
        process that made it hands the page link back: the channel carries no
        class of OMO's but the contract's. The last row is still the one
        pending unless it ended."""
        current = self._current
        return dict(count=self.count, rows=[as_row(row) for row in self.rows], pending=current is not None,
                    origin=getattr(self, "_origin", None), sent_at=self._sent_at if current is not None else None,
                    state_at=self._state_at)

    def restore(self, record: dict) -> None:
        """Take the recording over from the process that exported ``record``:
        its rows are the run's from here, and the Keeper saves them."""
        self.count = record["count"]
        self.rows = deque((Step(*values) for values in record["rows"]), maxlen=self.rows.maxlen)
        self._current = self.rows[-1] if record["pending"] else None
        self._origin, self._sent_at, self._state_at = record["origin"], record["sent_at"], record["state_at"]

    def snapshot(self, now):
        # Finished rows are immutable. Copy only references while holding the
        # relay lock, then compute distributions and write on the manager thread.
        details = dict(steps=self.count)
        row = self._current
        if row is not None:
            details["pending"] = dict(generation=row.generation, sequence=row.sequence, paused=row.paused,
                                      elapsed_ms=round((now - self._sent_at) * 1000, 3),
                                      receipt=row.receipt_ms is not None, state=row.state_wait_ms is not None)
        elif self._state_at is not None:
            details["waiting_command_ms"] = round((now - self._state_at) * 1000, 3)
        return details, [r for r in islice(reversed(self.rows), 256) if r is not row]

    def save(self, path):
        """After controller exit and handoff, outside the relay lock."""
        self.interrupt("ended")
        result = dict(steps=self.count, dropped=self.count - len(self.rows), **summary(self.rows))
        names = [f.name for f in fields(Step)]
        with open(path, "x", newline="", encoding="utf-8",
                  opener=lambda p, flags: os.open(p, flags, 0o600)) as out:
            writer = csv.writer(out)
            writer.writerow(names)
            for row in self.rows:
                writer.writerow(round(v, 4) if isinstance(v, float) else v
                                for v in (getattr(row, name) for name in names))
        return dict(file=path.name, saved=len(self.rows), **result)
