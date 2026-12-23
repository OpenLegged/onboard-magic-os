"""Board timing without an attached device or a browser."""

import csv
from dataclasses import replace
from types import SimpleNamespace

import pytest

from omo.manage import KEPT_RUNS, Keeper
from omo.real import timing
from omo.real.control_log import ControlLog
from omo.real.timing import StartupTiming
from tests.omo.test_live_control import _request, _start
from tests.omo.test_real_supervisor import rig as rig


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
        stats = dict(_worker_start=rig.clock(), compute_ms=1., cpu_ms=.8, inference_ms=.4, calls=1,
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
    assert rows.fieldnames[-1] == "q_des_clips"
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
