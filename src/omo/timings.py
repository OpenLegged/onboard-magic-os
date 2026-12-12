"""What a run cost on this host's own clock, read at every control step and
told as distributions: an average hides the steps that ran late.

Every stamp is one monotonic clock, this host's — nothing here compares the
clocks of two machines, so nothing here is an end-to-end latency. A step
begins when the host has the adapter's state and goes to work. Its period is
beginning to beginning: a page, a wire or the host's own compute each shows
in it, by how long it held the next beginning back.

What is late is said with the numbers — a period or a compute past
``LATE`` times the project's own period — and that is all. The thresholds of
the first robot are not frozen, so this reports and judges nothing.
"""

from __future__ import annotations

import dataclasses
import math
import time
from collections.abc import Callable

#: A period or a compute past this many of the project's periods is counted as late.
LATE = 1.5


def _nearest_rank(ordered: list[float], fraction: float) -> float:
    return ordered[max(0, math.ceil(fraction * len(ordered)) - 1)]


@dataclasses.dataclass(frozen=True)
class Spread:
    """Samples of one measure as they were: the middle, the tail and the
    worst of them, in seconds. The mean is not kept — it hides the late."""

    count: int
    median: float | None
    p99: float | None
    worst: float | None

    @classmethod
    def of(cls, samples: list[float]) -> Spread:
        ordered = sorted(samples)
        if not ordered:
            return cls(0, None, None, None)
        return cls(
            len(ordered), _nearest_rank(ordered, 0.5), _nearest_rank(ordered, 0.99), ordered[-1]
        )

    def __str__(self) -> str:
        if self.count == 0:
            return "none"
        return (
            f"median {_in_ms(self.median)} / p99 {_in_ms(self.p99)} / max {_in_ms(self.worst)} ms"
        )


@dataclasses.dataclass(frozen=True)
class TimingReport:
    """A run's timings. ``period`` is step to step; ``compute`` is the
    state in hand to the command ready; ``answer`` is the command sent to
    its receipt in."""

    steps: int
    period_s: float
    period: Spread
    compute: Spread
    answer: Spread
    late_periods: int
    longest_late_run: int
    late_computes: int

    def __str__(self) -> str:
        return (
            f"{self.steps} steps, {_ms(self.period_s)} each by the project; "
            f"step to step {self.period}, {self.late_periods} over {_ms(LATE * self.period_s)}"
            f" ({LATE:g} x the period), {self.longest_late_run} in a row at most; "
            f"state to command {self.compute}, {self.late_computes} over {_ms(self.period_s)}; "
            f"command to receipt {self.answer}"
        )


def _in_ms(seconds: float) -> str:
    return f"{seconds * 1000:.1f}"


def _ms(seconds: float) -> str:
    return f"{_in_ms(seconds)} ms"


class Timings:
    """Read at every control step of a run, on one clock (``clock``, for a
    test's sake)."""

    def __init__(self, period_s: float, clock: Callable[[], float] = time.monotonic, *, history: bool = True):
        self.period_s = float(period_s)
        self._clock = clock
        self._began: float | None = None
        self._ready: float | None = None
        self._steps = 0
        # The page owns live statistics. Only a timed CLI run needs a distribution.
        self._history = history
        self._last_answer = None
        self._periods: list[float] = []
        self._computes: list[float] = []
        self._answers: list[float] = []

    def began(self) -> None:
        """The host has the state and goes to work."""
        now = self._clock()
        if self._history and self._began is not None:
            self._periods.append(now - self._began)
        self._steps += 1
        self._began = now
        self._ready = None

    def computed(self) -> None:
        """The command is ready, from the state the step began with."""
        self._ready = self._clock()
        if self._history:
            self._computes.append(self._ready - (self._began or 0.0))

    def answered(self) -> None:
        """The adapter's receipt of that command is in."""
        if self._ready is None:
            return
        self._last_answer = self._clock() - self._ready
        if self._history:
            self._answers.append(self._last_answer)

    def latest_ms(self) -> dict:
        """At send time the current computation and the preceding round trip are known."""
        assert self._ready is not None and self._began is not None
        return {
            "compute_ms": (self._ready - self._began) * 1000,
            "receipt_ms": self._last_answer * 1000 if self._last_answer is not None else None,
        }

    def report(self) -> TimingReport | None:
        if not self._history:
            return None
        limit = LATE * self.period_s
        late = [period > limit for period in self._periods]
        return TimingReport(
            self._steps,
            self.period_s,
            Spread.of(self._periods),
            Spread.of(self._computes),
            Spread.of(self._answers),
            sum(late),
            _longest_run(late),
            sum(compute > self.period_s for compute in self._computes),
        )


def _longest_run(flags: list[bool]) -> int:
    longest = current = 0
    for flag in flags:
        current = current + 1 if flag else 0
        longest = max(longest, current)
    return longest
