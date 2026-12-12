"""Read-only real device profiles and calibrated data, with no ROS or hardware."""

import copy
import json
import math
from dataclasses import replace

import pytest
import yaml

from omo._cli import main
from omo._errors import AdapterError, ManifestError
from omo.adapter import load_manifest, validate_manifest
from omo.adapter.manifest import read_yaml
from omo.real import describe, map_recording
from omo.real.proposals import compute_proposals
from tests.omo.conftest import Q1, ROOT, write_arm_project

EXAMPLE = ROOT / "adapters" / "example"
REPLAY = [
    "adapter", "replay", str(EXAMPLE), str(EXAMPLE / "recording.json"),
    "--calibration", str(EXAMPLE / "calibration.yaml"), "--device-id", "demo", "--json",
]


@pytest.fixture
def profile():
    return load_manifest(EXAMPLE)


@pytest.fixture
def calibration():
    return read_yaml(EXAMPLE / "calibration.yaml")


@pytest.fixture
def recording():
    return json.loads((EXAMPLE / "recording.json").read_text())


def test_local_listing_has_no_authority_even_with_valid_endpoints(capsys):
    assert main(["adapter", "list-io", str(EXAMPLE), "--json"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert not report["output_enabled"]
    assert "protection.sender_watchdog" in report["pending"]
    assert [ep["direction"] for ep in report["endpoints"]] == ["read", "read", "write", "call"]
    assert main(["adapter", "list-io", str(Q1), "--json"]) == 2
    q1 = json.loads(capsys.readouterr().out)
    assert not q1["endpoints"]
    assert not q1["output_enabled"]
    assert "io.joint_state: unknown" in q1["differences"]


@pytest.mark.parametrize(("field", "value"), [
    ("topic", "relative"), ("node", "node"), ("type", "bad/type"),
    ("type", "pkg/srv/Service"), ("direction", "write"),
])
def test_endpoint_errors_are_specific(profile, field, value):
    profile.document["io"]["joint_state"][field] = value
    with pytest.raises(AdapterError, match=f"io.joint_state.{field}"):
        describe(profile)


def test_empty_io_and_duplicate_vendor_names_rejected(profile):
    for section in ("io", "limits", "protection"):
        doc = copy.deepcopy(profile.document)
        doc[section][next(iter(doc[section]))] = {}
        with pytest.raises(ManifestError, match="empty mapping"):
            validate_manifest(doc)
    profile.document["joints"]["vendor_map"]["joint0"] = "B"
    with pytest.raises(ManifestError, match="same vendor name"):
        validate_manifest(profile.document)


def test_bad_yaml_or_missing_input_is_an_error(capsys, tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text("adapter: null\n")
    assert main(["adapter", "list-io", str(path)]) == 1
    assert "must be a mapping" in capsys.readouterr().err
    for args in (["--samples", "2"], ["--timeout", "nan"], ["--samples", "-1"]):
        assert main(["adapter", "inspect", str(EXAMPLE), *args]) == 1


def test_replay_sample_only_is_offline(capsys):
    assert main(REPLAY) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["output_enabled"] is False
    assert report["calibration_version"] == "1"
    assert [s["sequence"] for s in report["states"]] == [1, 2]
    assert "proposals" not in report


def test_joint_order_sign_and_imu_calibration(profile, calibration, recording):
    imu = calibration["imu"]
    imu["sensor_to_body_wxyz"] = [math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
    imu["gyro_bias_rad_s"] = [-1, 0, 0]
    first, second = map_recording(profile, calibration, "demo", recording)
    assert [j.name for j in first.joints] == ["joint0", "joint1"]
    assert [j.position for j in first.joints] == pytest.approx([0.1, 0.3])
    assert [j.velocity for j in first.joints] == pytest.approx([0.1, 0])
    assert second.joints[0].position == pytest.approx(0.102)
    assert first.imu.angular_velocity == pytest.approx((0, 1, 0))
    assert first.imu.orientation == pytest.approx((math.sqrt(0.5), 0, 0, -math.sqrt(0.5)))
    assert first.imu.linear_acceleration == pytest.approx((0, 0, 9.81))


def test_another_profile_maps_nested_rows_and_degrees(profile, calibration, recording, tmp_path):
    doc = profile.document
    for data in (doc, calibration, recording):
        data["adapter"]["id"] = "another"
    entry = doc["io"]["joint_state"]
    entry["topic"] = "/other/state"
    entry["type"] = "my_driver/msg/JointArray"
    entry["fields"].update(items="body.joints", name="id", position="angle", velocity="rate")
    entry["units"].update(position="deg", velocity="deg/s")
    (tmp_path / "adapter.yaml").write_text(yaml.safe_dump(doc))
    second = load_manifest(tmp_path)
    for pair in recording["samples"]:
        pair["joint_state"] = {
            "header": pair["joint_state"]["header"],
            "body": {"joints": [
                {"id": "B", "angle": 90, "rate": 180, "effort": 2.0},
                {"id": "A", "angle": 0, "rate": 0, "effort": 0.0},
            ]},
        }
    assert describe(second)["endpoints"][0]["name"] == "/other/state"
    state = map_recording(second, calibration, "demo", recording)[0]
    assert state.joints[1].position == pytest.approx(-math.pi / 2)
    assert state.joints[1].velocity == pytest.approx(-math.pi)
    assert state.joints[1].effort == -2.0


@pytest.mark.parametrize(("change", "reason"), [
    (lambda c, r: c.update(device_id="other"), "device_id"),
    (lambda c, r: r.update(model="different"), "model mismatch"),
    (lambda c, r: r["adapter"].update(version="0"), "version mismatch"),
    (lambda c, r: c["joints"].pop("joint0"), "cover exactly"),
    (lambda c, r: c["joints"]["joint0"].update(direction=0), "direction"),
    (lambda c, r: r["samples"][0].update(received_s=200), "stale"),
    (lambda c, r: r["samples"].reverse(), "out-of-order"),
    (lambda c, r: r["samples"][1]["imu"]["header"].update(stamp=100.002), "sensor skew"),
    (lambda c, r: r["samples"][0]["imu"].update(orientation=[0]*4), "unit quaternion"),
    (lambda c, r: r["samples"][0]["imu"].update(orientation_covariance=[-1]), "unavailable"),
    (lambda c, r: r["samples"][0]["joint_state"].update(name=["A", "A"]), "duplicate"),
    (lambda c, r: r["samples"][0]["joint_state"].update(position=[True, 0]), "finite"),
    (lambda c, r: r["samples"][0]["joint_state"].update(velocity=[0]), "zip"),
    (lambda c, r: r["samples"][0]["joint_state"].update(effort=[1, math.nan]), "finite"),
])
def test_bad_input_never_becomes_valid_feedback(profile, calibration, recording, change, reason):
    change(calibration, recording)
    with pytest.raises(AdapterError, match=reason):
        map_recording(profile, calibration, "demo", recording)


def test_replay_records_proposals_and_detects_mode_or_frequency_mismatch(
    profile, tmp_path, capsys
):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    project = write_arm_project(tmp_path / "project")
    args = [*REPLAY, "--project", str(project)]
    assert main(args) == 0
    report = json.loads(capsys.readouterr().out)
    assert len(report["proposals"]) == len(report["states"]) == 2
    assert report["proposals"][0]["mode"] == "position_pd"
    assert report["output_enabled"] is False
    args[2] = str(tmp_path)
    for section, value, reason in [
        ("rates", 100, "50 Hz"), ("modes", ["effort"], "not supported"),
        ("limit", [-1, 1], "effort range"),
    ]:
        doc = copy.deepcopy(profile.document)
        if section == "rates":
            doc["io"]["rates"]["control_hz"] = value
        elif section == "modes":
            doc["capabilities"]["command_modes"] = value
        else:
            doc["limits"]["effort"]["joint0"] = value
        (tmp_path / "adapter.yaml").write_text(yaml.safe_dump(doc))
        assert main(args) == 2
        report = json.loads(capsys.readouterr().out)
        assert reason in " ".join(report["differences"])
        assert "proposals" not in report


def test_proposal_reference_is_comparable_despite_new_session_ids(tmp_path, capsys):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    project = write_arm_project(tmp_path / "project")
    args = [*REPLAY, "--project", str(project)]
    assert main(args) == 0
    report = json.loads(capsys.readouterr().out)
    assert all("session" not in row for row in report["proposals"])
    ref = tmp_path / "reference.json"
    ref.write_text(json.dumps(report))
    args += ["--reference", str(ref)]
    assert main(args) == 0
    assert json.loads(capsys.readouterr().out)["reference_matched"]
    inputs = report["proposals"][0]["observations"]
    assert inputs["pd-joint-position"] == pytest.approx([0.1, 0.3])
    assert inputs["pd-joint-velocity"] == pytest.approx([0.1, 0])
    original = inputs["pd-joint-position"][1]
    inputs["pd-joint-position"][1] += 0.01
    ref.write_text(json.dumps(report))
    assert main(args) == 2
    assert "proposals[0].observations.pd-joint-position[1]" in capsys.readouterr().out
    inputs["pd-joint-position"][1] = original
    report["proposals"][0]["targets"]["joint0"]["q_des"] += 0.01
    ref.write_text(json.dumps(report))
    assert main(args) == 2
    assert "proposals[0].targets.joint0.q_des" in capsys.readouterr().out
    assert main([*args, "--atol", "0.02"]) == 0


def test_device_proposals_reject_simulation_truth(profile, calibration, recording, tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    states = map_recording(profile, calibration, "demo", recording)
    states[0] = replace(states[0], qpos=(0.1, 0.3), qvel=(0.1, 0))
    with pytest.raises(AdapterError, match="without simulation coordinates"):
        compute_proposals(profile, states, write_arm_project(tmp_path / "project"))


def test_higher_sampling_rate_does_not_accelerate_controller(tmp_path, capsys, recording):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    project = write_arm_project(tmp_path / "project")
    extra = copy.deepcopy(recording["samples"][0])
    extra["received_s"] += 0.01
    for key in ("joint_state", "imu"):
        extra[key]["header"]["stamp"]["nanosec"] += 10_000_000
    recording["samples"].insert(1, extra)
    filename = tmp_path / "fast.json"
    filename.write_text(json.dumps(recording))
    args = [*REPLAY, "--project", str(project)]
    args[3] = str(filename)
    assert main(args) == 0
    report = json.loads(capsys.readouterr().out)
    assert len(report["states"]) == 3
    assert [p["sample"] for p in report["proposals"]] == [1, 3]
    assert report["paired_hz"] == pytest.approx(100)
    last = recording["samples"][-1]
    last["received_s"] += 1
    for key in ("joint_state", "imu"):
        last[key]["header"]["stamp"]["sec"] += 1
    filename.write_text(json.dumps(recording))
    assert main(args) == 2
    assert "missed a control period" in capsys.readouterr().out
