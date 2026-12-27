"""Input timing diagnostics. Values are observations, never command gates."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from math import ceil

from botlab.compat import SLOTS


@dataclass(frozen=True, **SLOTS)
class InputTimes:
    """A control/monitor snapshot, retained independently of later ROS callbacks."""

    clock: str
    now: float
    received_at: float
    # Physical topic, monotonic reception, selected measurement time, packet sequence.
    topics: tuple[tuple[str, float, float, int], ...]

    @property
    def skew_ms(self):
        stamps = [stamp for _, _, stamp, _ in self.topics]
        return (max(stamps) - min(stamps)) * 1000


class Freshness:
    """Accumulate only on the display thread. Repeated reads don't renew a topic."""

    def __init__(self):
        self._history = {}
        self._count = self._reused = 0
        self._totals = {"age": 0., "skew": 0.}
        self._maxima = dict(self._totals)
        self._recent = {key: deque(maxlen=256) for key in self._totals}

    def report(self, sample: InputTimes):
        inputs = {}
        reused = False
        for topic, rx, stamp, seq in sample.topics:
            history = self._history.get(topic)
            if history is None:
                history = self._history[topic] = deque(maxlen=256)
            if history and (rx <= history[-1][0] or stamp <= history[-1][1]):
                reused = True
                rx = history[-1][0]
            else:
                history.append((rx, stamp, seq))
            # Sequence deltas count arrivals even between slower web snapshots.
            while len(history) > 1 and history[1][0] <= sample.received_at - 1:
                history.popleft()
            start, _, first_seq = history[0]
            elapsed = rx - start
            hz = None
            if sample.received_at - rx >= 1:
                hz = 0.
            elif len(history) > 1 and elapsed > 0:
                hz = round((history[-1][2] - first_seq) / elapsed, 3)
            inputs[topic] = {
                "age_ms": round((sample.now - stamp) * 1000, 3),
                "receipt_age_ms": round((sample.received_at - rx) * 1000, 3),
                "hz": hz,
            }
        self._count += 1
        self._reused += int(reused)
        result = {"clock": sample.clock, "inputs": inputs, "reused_frames": self._reused, "frames": self._count}
        age = max(row["age_ms"] for row in inputs.values())
        for key, value in (("age", age), ("skew", sample.skew_ms)):
            self._totals[key] += value
            self._maxima[key] = max(self._maxima[key], value)
            recent = self._recent[key]
            recent.append(value)
            result[f"{key}_ms"] = round(value, 3)
            result[f"mean_{key}_ms"] = round(self._totals[key] / self._count, 3)
            result[f"max_{key}_ms"] = round(self._maxima[key], 3)
            result[f"p95_{key}_ms"] = round(sorted(recent)[ceil(.95 * len(recent)) - 1], 3)
        return result
