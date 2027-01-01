"""Offline robot trajectories, independent of the plot, ROS and physical hardware."""

import csv
import json
import os
import threading
from dataclasses import replace

import numpy as np
import pytest
from botlab.observations import projected_gravity_from_quaternion

from omo.contract import (
    EFFORT,
    IDLE,
    CommandFrame,
    Effort,
    ImuSample,
    JointSample,
    PositionPd,
    RobotState,
)
from omo.real import recording
from omo.real.freshness import InputTimes
from omo.real.recording_store import handle, prepare
from tests.omo.support import _profile


@pytest.fixture
def metadata(tmp_path):
    return dict(prepare(tmp_path, "demo", "project", "build", "policy"), recorder_pid=os.getpid())


def _sample():
    state = RobotState("demo", 1, 15, 933., IDLE,
                       (JointSample("joint1", .3, -.2, 5.), JointSample("joint0", .08, .1, 1.)), (),
                       ImuSample((.8, 0., .6, 0.), (.01, .02, .03), (1., 2., 3.)),
                       measurements={"height": (.8,)})
    sent = CommandFrame("demo", 2, "session", "omo", "run", 1, 40., targets=(
        ("joint0", PositionPd(.04, -.05, 4., .4, 2., -6., 6.)),
        ("joint1", PositionPd(.2, .5, 2., .3, 1., -6., 6.)),
    ))
    times = InputTimes("ros", 933.005, 22.,
                       (("/bench/imu", 21.999, 932.999, 21), ("/bench/joints", 21.998, 933., 27)))
    return state, sent, times


def _append(rec, step=1):
    rec.append(*_sample(), step=step, requested_at=22. + step * .02, published_at=22.001 + step * .02,
               write_sequence=10 * step + 1, raw_action=(-.01, .5))


def _summary(directory):
    rows = handle(directory, "demo", {"op": "robot.recordings", "id": 1})["recordings"]
    assert len(rows) == 1
    return rows[0]


def test_policy_trajectory(tmp_path, metadata):
    rec = recording.Recording(tmp_path, metadata, _profile())
    assert _summary(tmp_path)["status"] == "recording"
    for step in range(1, 101):
        _append(rec, step)
    rec.close()
    summary = _summary(tmp_path)
    assert summary["samples"] == 100 and summary["dropped"] == 0
    assert summary["hz"] == pytest.approx(50)
    assert summary["status"] == "ready"
    assert {p.suffix for p in tmp_path.iterdir()} == {".json", ".npz", ".csv"}
    assert all(not p.stat().st_mode & 0o077 for p in tmp_path.iterdir())
    base = tmp_path / metadata["recording_id"]
    assert (base.with_suffix(".npz")).stat().st_size == summary["npz_size"]
    with np.load(base.with_suffix(".npz"), allow_pickle=False) as data:
        assert all(not d.dtype.hasobject for d in data.values())
        meta = json.loads(str(data["metadata_json"]))
        assert meta["calibration"]["joints"]["joint1"]["direction"] == -1
        assert meta["joint_coordinates"] == "calibrated" and meta["complete"]
        assert meta["clock"] == "ros"
        assert meta["mode"] == "position_pd" and "lifecycle" not in str(meta)
        assert meta["sensors"] == {"sensor_0": "height"} and data["sensor_0"].shape == (100, 1)
        assert data["joint_names"].tolist() == ["joint0", "joint1"]
        assert data["topic_names"].tolist() == ["/bench/joints", "/bench/imu"]
        assert data["step"].tolist() == list(range(1, 101))
        assert data["joint_pos"].shape == (100, 2)
        assert data["joint_pos"][0].tolist() == [.08, .3]
        assert data["joint_vel"][0].tolist() == [.1, -.2]
        assert data["joint_effort"][0].tolist() == [1., 5.]
        assert data["imu_valid"].all()
        assert data["imu_gyro"][0].tolist() == [.01, .02, .03]
        np.testing.assert_allclose(data["projected_gravity"][0],
                                   projected_gravity_from_quaternion(data["imu_quat"][0]))
        assert data["q_des"][0].tolist() == [.04, .2]
        assert data["tau_ff"][0].tolist() == [2., 1.]
        assert data["raw_action"][0].tolist() == [-.01, .5]
        assert data["topic_sequence"][0].tolist() == [27, 21]
        assert data["topic_stamp"][0].tolist() == [933., 932.999]
        assert data["topic_received_at"][0].tolist() == [21.998, 21.999]
        assert data["age_ms"][0] == pytest.approx(6.)
        assert data["skew_ms"][0] == pytest.approx(1.)
        assert data["write_sequence"][-1] == 1001
        assert data["published_at"][-1] == pytest.approx(24.001)
    with base.with_suffix(".csv").open() as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == 100 and rows[4]["step"] == "5"
    assert rows[4]["joint_pos[joint0]"] == "0.08"
    assert rows[4]["q_des[joint1]"] == "0.2"
    assert rows[4]["imu_quat[y]"] == "0.6"
    assert rows[4]["topic_sequence[/bench/imu]"] == "21"
    assert rows[4]["raw_action[0]"] == "-0.01"


def test_missing_imu_on_first_read_does_not_fake_observations(tmp_path, metadata):
    rec = recording.Recording(tmp_path, dict(metadata, kind="observe"), _profile())
    state, _, times = _sample()
    rec.append(replace(state, imu=None), None, replace(times, topics=times.topics[1:]),
               step=1, requested_at=22., published_at=None, write_sequence=None)
    rec.append(state, None, times, step=2, requested_at=22.02, published_at=None, write_sequence=None)
    rec.close()
    assert _summary(tmp_path)["status"] == "ready"
    with np.load(next(tmp_path.glob("*.npz")), allow_pickle=False) as data:
        assert data["imu_valid"].tolist() == [False, True]
        assert np.isnan(data["imu_quat"][0]).all() and np.isfinite(data["imu_quat"][1]).all()
        assert np.isnan(data["topic_stamp"][0, 1]) and data["topic_stamp"][1, 1] == 932.999
        for key in ("q_des", "tau", "published_at", "write_sequence", "raw_action"):
            assert key not in data
    with next(tmp_path.glob("*.csv")).open() as file:
        assert next(csv.DictReader(file))["imu_gyro[x]"] == ""


def test_effort_no_imu_or_timing(tmp_path, metadata):
    rec = recording.Recording(tmp_path, metadata, _profile())
    state, sent, _ = _sample()
    sent = replace(sent, mode=EFFORT, targets=(("joint1", Effort(.2)), ("joint0", Effort(.5))))
    rec.append(replace(state, imu=None), sent, None, step=1, requested_at=1., published_at=1.1, write_sequence=9)
    rec.close()
    with np.load(next(tmp_path.glob("*.npz")), allow_pickle=False) as data:
        assert data["tau"].tolist() == [[.5, .2]]
        assert "q_des" not in data and np.isnan(data["age_ms"][0])


def test_empty_recording(tmp_path, metadata):
    rec = recording.Recording(tmp_path, metadata, _profile())
    rec.close()
    assert _summary(tmp_path)["status"] == "error"
    assert [path.suffix for path in tmp_path.iterdir()] == [".json"]


def test_writer_stall_cannot_block_control_and_counts_overflow(tmp_path, metadata, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    row = recording._Layout.row

    def blocked(*args):
        entered.set()
        assert release.wait(3)
        return row(*args)

    monkeypatch.setattr(recording._Layout, "row", blocked)
    monkeypatch.setattr(recording, "_QUEUE", 2)
    rec = recording.Recording(tmp_path, metadata, _profile())
    _append(rec)
    assert entered.wait(2)
    for step in range(2, 11):
        _append(rec, step)
    release.set()
    rec.close()
    summary = _summary(tmp_path)
    assert summary["status"] == "partial" and summary["samples"] == 3 and summary["dropped"] == 7


def test_limit_keeps_downloadable_prefix(tmp_path, metadata, monkeypatch):
    monkeypatch.setattr(recording, "_MAX_ROWS_BYTES", 1024)
    rec = recording.Recording(tmp_path, metadata, _profile())
    for step in range(10):
        _append(rec, step)
    rec.close()
    summary = _summary(tmp_path)
    assert summary["status"] == "partial" and 0 < summary["samples"] < 10
    assert summary["samples"] + summary["dropped"] == 10
    with np.load(next(tmp_path.glob("*.npz"))) as data:
        assert len(data["step"]) == summary["samples"]


def test_archive_failure_does_not_publish_files_or_raise(tmp_path, metadata, monkeypatch):
    def failed(*args, **kwargs):
        raise OSError("private path")

    monkeypatch.setattr(np, "savez", failed)
    rec = recording.Recording(tmp_path, metadata, _profile())
    _append(rec)
    rec.close()
    summary = _summary(tmp_path)
    assert summary["status"] == "error" and "private path" not in summary["error"]
    assert [path.suffix for path in tmp_path.iterdir()] == [".json"]


def test_calibration_respects_zero_feedforward_and_sensor_coordinates(tmp_path, metadata):
    manifest = _profile()
    manifest.document["io"]["joint_command"]["fixed_fields"] = {"effort": 0.}
    manifest = manifest.for_live("uncalibrated", calibration=True)
    kwargs = dict(metadata, device_id="uncalibrated", kind="calibration")
    rec = recording.Recording(tmp_path, kwargs, manifest)
    state, sent, _ = _sample()
    rec.append(replace(state, imu=None), sent, None, step=1, requested_at=1., published_at=1.1, write_sequence=9)
    rec.close()
    with np.load(next(tmp_path.glob("*.npz"))) as data:
        meta = json.loads(str(data["metadata_json"]))
        assert meta["joint_coordinates"] == "sensor" and not meta["complete"]
        assert meta["feedforward_joints"] == []
        assert data["tau_ff"].tolist() == [[0., 0.]]


def test_id_must_be_fresh_and_local(tmp_path, metadata):
    manifest = _profile()
    with pytest.raises(ValueError):
        recording.Recording(tmp_path, dict(metadata, recording_id="../escape"), manifest)
    rec = recording.Recording(tmp_path, metadata, manifest)
    with pytest.raises(FileExistsError):
        recording.Recording(tmp_path, metadata, manifest)
    rec.close()
