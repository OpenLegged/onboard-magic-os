"""Host timing diagnostics: step timings, independent live watchdogs and board control logs."""

from __future__ import annotations

import csv
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from omo.manage import KEPT_RUNS, Keeper
from omo.real import timing
from omo.real.control_log import ControlLog
from omo.real.freshness import Freshness, InputTimes
from omo.real.sender import Sender
from omo.real.timing import NO_EXPIRY, StartupTiming, command_deadline
from omo.timings import Spread, Timings
from tests.omo.test_live_control import _link, _reply, _request, _start
from tests.omo.test_real_sender import stamp
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import rig as rig

# -- timings ----------------------------------------------------------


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

# -- feedback timing --------------------------------------------------


def test_display_separates_ros_measurement_age_from_monotonic_receipt_age():
    metrics = Freshness()
    state = ("/state", 9.99, 99.97, 1)
    imu = ("/imu", 9.9, 99.90, 2)
    first = metrics.report(InputTimes("ros", 100., 10., (state, imu)))
    assert first["clock"] == "ros" and first["frames"] == 1 and first["reused_frames"] == 0
    assert first["inputs"]["/state"] == {"age_ms": 30., "receipt_age_ms": 10., "hz": None}
    assert first["age_ms"] == 100. and first["skew_ms"] == 70.

    # Ten arrivals on the first topic between display frames. A duplicate
    # IMU stamp must retain its original reception time.
    state = ("/state", 10.01, 100., 11)
    duplicate = ("/imu", 10.01, 99.90, 3)
    second = metrics.report(InputTimes("ros", 100.02, 10.02, (state, duplicate)))
    assert second["inputs"]["/state"]["hz"] == 500.
    assert second["inputs"]["/imu"] == {"age_ms": 120., "receipt_age_ms": 120., "hz": None}
    assert second["frames"] == 2 and second["reused_frames"] == 1
    assert second["age_ms"] == second["max_age_ms"] == second["p95_age_ms"] == 120.
    assert second["skew_ms"] == second["max_skew_ms"] == second["p95_skew_ms"] == 100.
    assert second["mean_age_ms"] == 110. and second["mean_skew_ms"] == 85.
    silent = metrics.report(InputTimes("ros", 105., 15., (state, imu)))
    assert silent["reused_frames"] == 2 and silent["age_ms"] == 5100.
    assert all(row["hz"] == 0. for row in silent["inputs"].values())


def test_receipt_clock_single_input_has_no_skew_and_bounded_recent_percentile():
    metrics = Freshness()
    for i in range(300):
        now = 10. + i
        rx = now - (.5 if i < 44 else .01)
        report = metrics.report(InputTimes("receipt", now, now, (("/joints", rx, rx, i),)))
    assert report["clock"] == "receipt" and report["frames"] == 300 and report["reused_frames"] == 0
    assert report["max_age_ms"] == 500. and report["p95_age_ms"] == 10.
    assert report["age_ms"] == report["inputs"]["/joints"]["receipt_age_ms"] == 10.
    assert report["skew_ms"] == report["max_skew_ms"] == report["p95_skew_ms"] == 0.


@pytest.mark.parametrize("timer", [None, "ttl_s", "health_s", "target_timeout_s"])
def test_watchdogs_are_independent_on_worker_wire_and_held_commands(rig, timer):
    guard = rig.guard
    guard.manifest = guard.manifest.for_live("demo")
    timers = {timer: .05} if timer else {}
    guard.manifest.document["protection"]["sender_watchdog"] = timers
    guard.ttl = timers.get("ttl_s")
    guard.health_s = timers.get("health_s")
    sender = Sender(arm(rig), send_checked=Mock(return_value=True), stop=Mock(return_value=True))
    channel = Mock()
    policy = _link(guard, channel)
    policy.log = ControlLog()
    _request(rig, policy, 900)
    assert policy.log.current.age_ms == pytest.approx(880)
    frame = replace(rig.frame, expires_at=command_deadline(guard.clock(), guard.ttl))
    channel.recv.return_value = _reply(policy, frame, rig.clock())
    assert policy.poll(guard) == frame
    assert policy.log.current.budget_ms == (50. if timer == "ttl_s" else None)
    assert (frame.expires_at == NO_EXPIRY) == (timer != "ttl_s")
    sender.tick(recording=rig.report, stamp=stamp(900), frame=frame)
    assert guard.output_deadline == timers.get("target_timeout_s")
    rig.clock.sleep(.08)
    guard.tick()
    if timer == "health_s":
        assert guard.phase == "fault" and "health stale" in guard.reason
    elif timer == "target_timeout_s":
        assert guard.phase == "stopping" and "expired" in guard.reason
    else:
        held = sender.tick(recording=rig.report, stamp=stamp(980))
        assert held.expires_at == command_deadline(guard.clock(), guard.ttl)
        assert guard.phase == "active"
        guard.tick(replace(rig.health, takeover=True))
        assert guard.phase == "fault" and "takeover" in guard.reason

# -- control log ------------------------------------------------------


def test_startup_keeps_first_publish_separate_from_feedback_age_and_command_times(monkeypatch):
    clock = SimpleNamespace(now=12.)
    monkeypatch.setattr(timing, "time", SimpleNamespace(monotonic=lambda: clock.now))
    startup = StartupTiming({"start_at": 10., "launch_at": 11.5})

    def run(argv, timeout):
        clock.now += timeout
        return argv

    command = startup.time_commands(run)
    with startup.phase("handoff"):
        assert command("private", .75) == "private"
        assert command("other", .25) == "other"
    log = ControlLog(capacity=1)
    step = log.request(14., 14., .005, .075)
    assert step.request_ms == 0
    assert "to_first_publish_ms" not in startup.report(log.first)
    step.wrote(1, 14.036, 14.037, None)
    step.wrote(2, 14.038, 14.039, None)
    log.request(14.04, 14.04, 0., .075)
    assert log.first is step and step not in log.rows
    assert startup.report(log.first) == {
        "phases_ms": {"prepare": 1500., "host": 500., "handoff": 1000.},
        "on_start_ms": [750., 250.],
        "to_first_request_ms": 4000., "to_first_publish_ms": 4037.,
        "armed_to_first_request_ms": 1000.,
        "launch_to_first_publish_ms": 2537., "first_request_to_publish_ms": 37.,
    }


def test_steps_are_bounded_and_separate_the_previous_command_from_new_calculation(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    log = ControlLog(capacity=2)
    assert log.save(7) is None
    log.request(0., 0., .002, .038)
    row = log.request(.020, .020, .005, .035)
    row.response(.035, .023, dict(compute_ms=10., inference_ms=2., calls=1, private="secret"), "received")
    log.active = row
    row.wrote(10, .036, .037, .077)
    following = log.request(.041, .040, .003, .037)
    row.wrote(11, .042, .044, .077)
    assert row.to_worker_ms == pytest.approx(3)
    assert row.from_worker_ms == pytest.approx(2)
    assert row.wait_send_ms == pytest.approx(1)
    assert row.first_output_ms == pytest.approx(17)
    assert row.margin_ms == pytest.approx(18)
    assert row.max_send_ms == pytest.approx(2)
    assert row.output_deadline_ms == pytest.approx(77)
    assert following.previous_left_ms == pytest.approx(36)
    assert following.late_ms == pytest.approx(1)
    assert not list(tmp_path.iterdir())
    summary = log.save(7)
    assert "q_des_clips" not in summary
    assert summary["last_sent"] == 2 and summary["last_step"] == 3 and summary["state"] == "waiting"
    path = tmp_path / "7.timing.csv"
    assert path.stat().st_mode & 0o077 == 0
    assert "secret" not in path.read_text()
    rows = list(csv.DictReader(path.read_text().splitlines()))
    assert [r["step"] for r in rows] == ["2", "3"]
    assert rows[0]["writes"] == "2" and rows[1]["compute_ms"] == ""
    with pytest.raises(FileExistsError):
        log.save(7)


def test_clip_counts_survive_eviction_and_ignore_republishes_and_display_drops(rig, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    guard, policy, channel = _start(rig)
    policy.log = log = ControlLog(capacity=2)
    for sequence, names in enumerate((["joint1"], ["joint1", "joint0"], []), 1):
        _request(rig, policy)
        frame = replace(rig.frame, sequence=sequence, expires_at=rig.clock() + guard.ttl)
        stats = dict(_worker_start=rig.clock(), compute_ms=1., cpu_ms=.8, measurement_setup_ms=.2, inference_ms=.4, calls=1,
                     clipped_joints=names)
        channel.recv.return_value = b"C" + policy.wire.pack_reply(frame, stats)
        assert policy.poll(guard) == frame
        assert "clipped_joints" not in policy.telemetry and "q_des_clips" not in policy.telemetry
        assert log.ready.q_des_clips == len(names)
        log.ready.display_drops += 1
        for i in range(2):
            log.ready.wrote(sequence * 2 + i, rig.clock(), rig.clock(), None)
        rig.clock.sleep(.02)
    assert not list(tmp_path.iterdir())
    assert log.save(8)["q_des_clips"] == {"joint0": 1, "joint1": 2}
    data = (tmp_path / "8.timing.csv").read_text()
    assert "joint0" not in data and "joint1" not in data
    rows = csv.DictReader(data.splitlines())
    assert rows.fieldnames[-2:] == ["q_des_clips", "measurement_setup_ms"]
    assert log.first.measurement_setup_ms == .2
    assert [r["q_des_clips"] for r in rows] == ["2", "0"]


def test_no_held_target_deadline_or_false_zero_budget_when_disabled(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    log = ControlLog()
    row = log.request(10., 10., .07, None)
    row.response(10.092, 10.012, dict(compute_ms=70., cpu_ms=48.), "received")
    row.budget_ms = 122.
    row.wrote(1, 10.093, 10.094, None)
    log.active = row
    following = log.request(10.095, 10.020, .01, None)
    assert row.margin_ms == pytest.approx(28)
    assert following.previous_left_ms is None
    log.save(2)
    a, b = csv.DictReader((tmp_path / "2.timing.csv").read_text().splitlines())
    assert a["output_deadline_ms"] == b["previous_left_ms"] == b["budget_ms"] == ""
    assert float(a["cpu_ms"]) == 48


def test_record_retention_covers_timing_files(tmp_path):
    for name in ("1.log", "1.timing.csv", "2.timing.csv", "extra.timing.csv"):
        (tmp_path / name).touch()
    Keeper._keep(SimpleNamespace(_runs=tmp_path), {"id": KEPT_RUNS + 1})
    assert not (tmp_path / "1.log").exists() and not (tmp_path / "1.timing.csv").exists()
    assert (tmp_path / "2.timing.csv").exists() and (tmp_path / "extra.timing.csv").exists()
