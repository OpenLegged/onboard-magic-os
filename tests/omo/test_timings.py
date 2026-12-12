"""What a run cost on the host's own clock: read at every step, told as it
was — the late steps counted, not averaged away."""

from __future__ import annotations

import pytest

from omo.timings import Spread, Timings


class Clock:
    def __init__(self, now: float = 0.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now


def step(timings: Timings, clock: Clock, begins: float, compute: float, answer: float) -> None:
    clock.now = begins
    timings.began()
    clock.now += compute
    timings.computed()
    clock.now += answer
    timings.answered()


def test_live_timings_use_current_compute_and_previous_receipt():
    clock = Clock()
    timings = Timings(0.02, clock)
    timings.began()
    clock.now = 0.004
    timings.computed()
    assert timings.latest_ms() == {"compute_ms": 4, "receipt_ms": None}
    clock.now = 0.011
    timings.answered()
    timings.began()
    clock.now = 0.013
    timings.computed()
    assert timings.latest_ms() == pytest.approx({"compute_ms": 2, "receipt_ms": 7})


def test_live_hil_keeps_no_per_step_history_or_summary():
    clock = Clock()
    timings = Timings(0.02, clock, history=False)
    for index in range(10000):
        step(timings, clock, index * 0.02, 0.009, 0.002)
    assert timings.report() is None
    assert not (timings._periods or timings._computes or timings._answers)
    assert timings.latest_ms() == pytest.approx({"compute_ms": 9, "receipt_ms": 2})


def test_a_run_is_read_on_the_hosts_clock_and_told_as_it_was():
    clock = Clock()
    timings = Timings(0.02, clock)
    for begins, compute, answer in (
        (0.0, 0.001, 0.002),
        (0.02, 0.0015, 0.0025),
        (0.06, 0.03, 0.002),
    ):
        step(timings, clock, begins, compute, answer)

    report = timings.report()

    assert report.steps == 3
    assert (
        report.period.count,
        report.period.median,
        report.period.p99,
        report.period.worst,
    ) == pytest.approx((2, 0.02, 0.04, 0.04))
    assert (report.compute.median, report.compute.worst) == pytest.approx((0.0015, 0.03))
    assert (report.answer.median, report.answer.worst) == pytest.approx((0.002, 0.0025))
    assert (report.late_periods, report.late_computes) == (1, 1)
    assert str(report) == (
        "3 steps, 20.0 ms each by the project; "
        "step to step median 20.0 / p99 40.0 / max 40.0 ms, 1 over 30.0 ms (1.5 x the period), 1 in a row at most; "
        "state to command median 1.5 / p99 30.0 / max 30.0 ms, 1 over 20.0 ms; "
        "command to receipt median 2.0 / p99 2.5 / max 2.5 ms"
    )


def test_the_late_periods_are_counted_as_they_came_in_a_row():
    clock = Clock()
    timings = Timings(0.02, clock)
    for begins in (0.0, 0.05, 0.1, 0.12, 0.17, 0.22, 0.27):
        step(timings, clock, begins, 0.001, 0.001)

    report = timings.report()

    assert report.period.count == 6
    assert (report.late_periods, report.longest_late_run) == (5, 3)


def test_a_run_with_one_step_has_no_period_and_a_run_with_none_says_so():
    clock = Clock()
    one = Timings(0.02, clock)
    step(one, clock, 0.0, 0.001, 0.001)
    assert one.report().period == Spread(0, None, None, None)
    assert str(one.report()).startswith(
        "1 steps, 20.0 ms each by the project; step to step none, 0 over 30.0 ms"
    )

    none = Timings(0.02, clock).report()
    assert none.steps == 0
    assert (none.compute.count, none.answer.count, none.late_periods, none.longest_late_run) == (
        0,
        0,
        0,
        0,
    )


def test_a_step_that_never_got_to_its_command_is_a_step_and_nothing_else():
    clock = Clock()
    timings = Timings(0.02, clock)
    step(timings, clock, 0.0, 0.001, 0.001)
    clock.now = 0.02
    timings.began()  # its input was not valid: no command was computed
    timings.answered()  # and so there is no answer to time

    report = timings.report()

    assert (report.steps, report.compute.count, report.answer.count) == (2, 1, 1)
