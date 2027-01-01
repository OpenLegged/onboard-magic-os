"""Board recording through the paired management, worker, ROS and archive boundaries."""
from __future__ import annotations

import base64
import csv
import json
import os
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from omo import authority
from omo._errors import AuthorityError, OmoError
from omo.adapter import load_manifest
from omo.adapter.manifest import _validate_profile
from omo.real import live, monitor, recording_store
from omo.real.worker import _decision
from tests.omo.conftest import profile_path
from tests.omo.deployment_fixture import controller_pythonpath, sim2real_document
from tests.omo.support import BOTH, Board, _profile
from tests.omo.test_authority_lifecycle import deploy
from tests.omo.test_live import STREAM
from tests.omo.test_live import local as local
from tests.omo.test_live_control import _reply, _request, _start
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_ros_port import ros as ros


def test_recording_protocol_matches_botlab(tmp_path):
    fixture = Path(__file__).parents[1] / "fixtures/omo-recording-v1.json"
    golden = json.loads(fixture.read_text())
    checkout = os.getenv("BOTLAB_CHECKOUT") or os.getenv("BOTLAB_ENGINE_REPO")
    engine = Path(checkout) if checkout else fixture.parents[3] / "BotLab"
    browser = engine / "src/domain/hil/golden" / fixture.name
    if browser.exists() or checkout or os.getenv("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
        assert json.loads(browser.read_text()) == golden

    # Exercise just the transport contract. The file format has separate round-trip tests.
    row, = golden["list"]["recordings"]
    stem = tmp_path / row["recording_id"]
    stem.with_suffix(".json").write_text(json.dumps(dict(row, device_id="demo", recorder_pid=12)))
    stem.with_suffix(".csv").write_bytes(b"step,requested_at\n1,100.0\n2,100.02\n")
    stem.with_suffix(".npz").write_bytes(b"abcde")
    key = row["recording_id"]
    for name, request in (
        ("list", dict(id=1, op="robot.recordings")),
        ("read", dict(id=2, op="robot.recording.read", recording_id=key, format="csv", offset=0)),
        ("remove", dict(id=3, op="robot.recording.delete", recording_id=key)),
    ):
        assert recording_store.handle(tmp_path, "demo", request) == golden[name]


def test_recording_only_by_paired_opt_in(local, monkeypatch):
    page, commands = local
    assert "robot_recording" not in page.ask("status")["capabilities"]
    assert "paired" in page.ask("robot.recordings")["error"]
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    assert page.ask("status")["capabilities"]["robot_recording"] == 1
    assert page.ask("robot.recordings")["recordings"] == []
    args = deploy(page, _profile().document, True)
    args.pop("seconds")
    assert not page.ask("start", record=True, **args)["ok"]  # simulation
    args["stream"] = STREAM
    assert not page.ask("robot.observe", record=1, **args)["ok"]
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    assert not page.ask("start", mode="real", device="demo", record=True, **args)["ok"]
    reply = page.ask("start", mode="real", device="demo", confirm_motion=True, record=True, **args)
    assert reply["ok"], reply
    record = commands[-1]["recording"]
    assert record["recording_id"] == reply["run"]["recording_id"]
    assert record["kind"] == "policy" and record["build_id"] == args["build_id"]
    assert record["device_id"] == "demo" and record["run_id"] == reply["run"]["id"]
    assert page.ask("robot.recordings")["ok"]
    assert not page.ask("robot.recording.read", recording_id=record["recording_id"], format="npz", offset=0)["ok"]
    assert page.ask("stop")["run"]["released"]


def test_observe_stays_read_only_when_recording(local, monkeypatch):
    page, _ = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    args = deploy(page, _profile().document, True)
    args.pop("seconds")
    original = monitor.command
    launched = []

    def watch(folder, device, options=None, *, recording):
        assert options is None
        launched.append(recording)
        return original(folder, device)

    monkeypatch.setattr(monitor, "command", watch)
    reply = page.ask("robot.observe", record=True, stream=STREAM, **args)
    assert reply["ok"], reply
    assert launched[0]["kind"] == "observe"
    assert reply["recording_id"] == launched[0]["recording_id"]
    page.hear("robot.sample")
    assert page.ask("robot.close", stream=STREAM)["ok"]


def test_recording_files_bounded_and_private(local, monkeypatch, tmp_path):
    page, _ = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    folder = tmp_path / "runs" / "recordings"
    meta = recording_store.prepare(folder, "demo", "p", "b", "observe")
    key = meta["recording_id"]
    info = folder / (key + ".json")
    payload = folder / (key + ".csv")
    data = bytes(range(256)) * 1024
    payload.write_bytes(data)
    meta.update(status="recording", samples=1, duration_s=0., hz=0., dropped=0,
                npz_size=0, csv_size=len(data), recorder_pid=os.getpid())
    info.write_text(json.dumps(meta))
    assert not page.ask("robot.recording.delete", recording_id=key)["ok"]
    read = dict(recording_id=key, format="csv", offset=0)
    assert not page.ask("robot.recording.read", **read)["ok"]
    meta.update(status="ready")
    info.write_text(json.dumps(meta))
    page.disconnect()
    page.connect()
    row, = page.ask("robot.recordings")["recordings"]
    assert row["recording_id"] == key and "recorder_pid" not in row
    for invalid in (dict(recording_id="../outside"), dict(format="json"), dict(offset=True),
                    dict(offset=-1), dict(offset=len(data)), dict(path="unexpected")):
        assert not page.ask("robot.recording.read", **{**read, **invalid})["ok"]
    recovered = bytearray()
    while len(recovered) < len(data):
        read["offset"] = len(recovered)
        part = page.ask("robot.recording.read", **read)
        assert part["size"] == len(data) and part["offset"] == len(recovered)
        chunk = base64.b64decode(part["data"], validate=True)
        assert 0 < len(chunk) <= recording_store.CHUNK
        recovered.extend(chunk)
    assert recovered == data
    other = tmp_path / "elsewhere"
    payload.rename(other)
    payload.symlink_to(other)
    assert not page.ask("robot.recording.read", **read)["ok"]
    assert page.ask("robot.recording.delete", recording_id=key)["ok"]
    assert other.read_bytes() == data and not info.exists()
    assert page.ask("robot.recordings")["recordings"] == []


def test_storage_limit_and_interrupted_writer(tmp_path, monkeypatch):
    folder = tmp_path / "recordings"
    meta = recording_store.prepare(folder, "a", "p", "b", "policy")
    key = meta["recording_id"]
    meta.update(status="recording", samples=12, duration_s=1., hz=11., dropped=0,
                npz_size=0, csv_size=0, recorder_pid=12345)
    (folder / (key + ".json")).write_text(json.dumps(meta))
    monkeypatch.setattr(recording_store, "MAX_RECORDINGS", 1)
    with pytest.raises(OmoError, match="storage full"):
        recording_store.prepare(folder, "a", "p", "b", "observe")
    monkeypatch.setattr(os, "kill", Mock(side_effect=ProcessLookupError))
    listing = dict(id=1, op="robot.recordings")
    assert recording_store.handle(folder, "a", listing)["recordings"][0]["status"] == "error"
    assert recording_store.handle(folder, "other", listing)["recordings"] == []
    with pytest.raises(OmoError):
        recording_store.handle(folder, "other", dict(id=2, op="robot.recording.delete", recording_id=key))


def test_action_is_bound_to_response_and_private(rig):
    guard, policy, channel = _start(rig)
    policy.session = replace(policy.session, record=True)
    _request(rig, policy)
    reply = _reply(policy, replace(rig.frame, sequence=1, expires_at=.04), 0)
    data = _decision(reply[1:], np.array([.125, -.25, .5]))
    channel.recv.side_effect = [data[:2], data[2:-1], data[-1:]]
    assert policy.poll(guard) is None and policy.poll(guard) is None
    assert policy.poll(guard).sequence == 1
    assert policy.raw_action == (.125, -.25, .5)
    assert "raw_action" not in policy.telemetry
    assert _decision(reply[1:], None) == reply
    _request_after = guard.clock() + policy.period_s
    rig.clock.now = _request_after
    _request(rig, policy)
    channel.recv.side_effect = [b"A\xff\xff"]
    with pytest.raises(AuthorityError, match="action length"):
        policy.poll(guard)


def test_record_from_policy_to_numpy_without_display(project, rig, ros, tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("PYTHONPATH", controller_pythonpath())
    board = Board(running=[BOTH[1]])
    monkeypatch.setattr(authority, "run_command", board.runner)
    profile_path(project).write_text(yaml.safe_dump(sim2real_document(_profile().document)))
    manifest = load_manifest(project)
    monkeypatch.chdir(tmp_path)
    directory = tmp_path / "recordings"
    meta = recording_store.prepare(directory, "demo", "p", "b", "policy")
    options = dict(confirm_motion=True, generation=7, recording=meta)
    lease = Mock(side_effect=lambda: sum(isinstance(item, dict) for item in ros.calls) < 10)
    lease.user_stop = True
    monkeypatch.setattr(live.robot_sample, "line", Mock(side_effect=OSError("no display")))
    log = live.ControlLog()
    live._drive(project, manifest, "demo", options, lease, log=log)
    row, = recording_store.handle(directory, "demo", dict(id=3, op="robot.recordings"))["recordings"]
    assert row["status"] == "ready", row
    sent = [r for r in log.rows if r.writes > 0]
    assert row["samples"] == len(sent) and sum(r.writes for r in sent) == 10
    stem = directory / meta["recording_id"]
    with np.load(stem.with_suffix(".npz"), allow_pickle=False) as data:
        assert data["write_sequence"].tolist() == [r.last_write - r.writes + 1 for r in sent]
        assert data["requested_at"].tolist() == [r.requested_at for r in sent]
        assert np.all(data["published_at"] >= data["requested_at"])
        assert data["raw_action"].shape[0] == len(sent)
        assert data["q_des"].shape == data["joint_pos"].shape == (len(sent), 2)
        assert np.all(np.isfinite(data["topic_received_at"]))
    with stem.with_suffix(".csv").open() as file:
        assert len(list(csv.DictReader(file))) == row["samples"]


def test_read_only_records_feedback_independently_of_display(project, ros, tmp_path, monkeypatch):
    profile_path(project).write_text(yaml.safe_dump(sim2real_document(_profile().document)))
    directory = tmp_path / "recordings"
    meta = recording_store.prepare(directory, "demo", "p", "b", "observe")
    monkeypatch.setattr(live, "Lease", lambda: Mock(side_effect=[True] * 5 + [False]))
    monkeypatch.setattr(live.signal, "signal", Mock())
    display = Mock(wraps=live.robot_sample.line)
    monkeypatch.setattr(live.robot_sample, "line", display)
    live.main(["observe", str(project), "demo", json.dumps(meta)])
    assert not any(isinstance(item, dict) for item in ros.calls)
    with np.load(directory / (meta["recording_id"] + ".npz"), allow_pickle=False) as data:
        assert not {"write_sequence", "q_des", "published_at", "raw_action"}.intersection(data.files)
        assert data["imu_valid"].all() and data["step"].tolist() == [1, 2, 3, 4, 5]
        assert data["joint_pos"].shape == (5, 2)
        assert np.all(np.diff(data["requested_at"]) > 0)
        assert 0 < display.call_count < len(data["step"])


def test_record_calibration_without_policy(ros, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=[BOTH[1]])
    monkeypatch.setattr(authority, "run_command", board.runner)
    directory = tmp_path / "recordings"
    meta = recording_store.prepare(directory, "demo", "p", "b", "calibration")
    doc = _profile().document
    doc["behaviors"]["hold"] = {
        "mode": "position_pd", "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": .5, "joint1": .8},
    }
    options = dict(confirm_motion=True, generation=5, recording=meta,
                   calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=.09))
    live._drive(tmp_path / "controller", _validate_profile(doc), "demo", options, Mock(return_value=True))
    with np.load(directory / (meta["recording_id"] + ".npz"), allow_pickle=False) as data:
        assert json.loads(str(data["metadata_json"]))["excitation"] == options["calibration"]
        assert "raw_action" not in data and not data["imu_valid"].any()
        assert data["step"].tolist() == data["write_sequence"].tolist()
        assert data["q_des"][-1, 1] > data["q_des"][0, 1] == pytest.approx(.3)
        np.testing.assert_allclose(data["joint_pos"][:, 1], .3)
