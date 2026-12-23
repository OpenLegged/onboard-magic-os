"""Join device-only declarations to the same BotLab inputs used by simulation."""
import io
import json
import zipfile
from shutil import copytree

import pytest
import yaml
from botlab._project import load_project
from botlab._release import WORKSPACE_ARCHIVE_MANIFEST, create_project_archive

from omo._errors import AdapterError, ManifestError
from omo.adapter import load_manifest, validate_manifest
from omo.adapter.manifest import read_yaml
from omo.manage import Refused, _read_archive, pack_archive
from omo.replay import ReplayController
from tests.omo.conftest import EXAMPLE, MAIN, profile_path


@pytest.fixture
def project(tmp_path):
    return copytree(EXAMPLE, tmp_path / "arm")


def edit(path, **fields):
    data = read_yaml(path)
    data.update(fields)
    path.write_text(yaml.safe_dump(data))


def test_profile_only_extracts_the_referenced_preset_in_any_order(project, tmp_path):
    manifest = read_yaml(profile_path(project))
    manifest["robot"]["preset"] = "assets/bench/arm.preset.yaml"
    files = [("assets/bench/arm.preset.yaml", (project / "arm.preset.yaml").read_bytes()),
             ("config/runtime.yaml", (project / "config/runtime.yaml").read_bytes()),
             ("config/sim2real.yaml", yaml.safe_dump(manifest).encode())]
    folder = tmp_path / "profile"
    data = pack_archive([("unused.preset.yaml", b"unused"), *files, ("policy.onnx", b"unused")])
    _read_archive(io.BytesIO(data), folder, profile_only=True)
    assert load_manifest(folder).preset == "assets/bench/arm.preset.yaml"
    assert {p.relative_to(folder).as_posix() for p in folder.rglob("*") if p.is_file()} == set(dict(files))
    duplicate = pack_archive([*files, ("unused", b""), ("unused", b"")])
    with pytest.raises(Refused, match="two files"):
        _read_archive(io.BytesIO(duplicate), folder, profile_only=True)


def test_profile_resolves_project_without_importing_controller_or_mutating_source(project):
    (project / "controller.py").write_text("raise AssertionError('must not run')")
    edit(project / "config/runtime.yaml", control_hz=25, transition_s=0.4)
    curves = {
        name: {"max_effort": 4, "rated_speed": 2, "no_load_speed": 6}
        for name in ("joint1", "joint0")
    }
    edit(project / "arm.preset.yaml", defaultJointPositions=[-0.3, 0.2], torqueSpeed=curves)
    path = profile_path(project)
    raw = read_yaml(path)
    manifest = validate_manifest(raw, path=path)
    assert manifest == load_manifest(project) == load_manifest(path)
    assert manifest.preset == "arm.preset.yaml"
    doc = manifest.document
    assert doc["io"]["rates"] == {"control_hz": 25, "command_hz": 200}
    assert doc["joints"]["canonical_order"] == ["joint0", "joint1"]
    assert "conditioning" not in doc
    assert manifest.control.limit_pd_target_to_joint_range is True
    assert manifest.control.torque_speed["joint0"].max_effort == 4
    assert doc["limits"]["position"] == {"joint0": [-2, 2], "joint1": [-2, 2]}
    assert raw == read_yaml(path)
    assert "canonical_order" not in raw["joints"]
    assert "control_hz" not in raw["io"]["rates"]
    assert "conditioning" not in raw


def test_device_may_tighten_but_not_widen_or_silently_complete_pending_limits(project):
    path = profile_path(project)
    raw = read_yaml(path)
    limits = raw["limits"]
    limits["position"] = None
    assert "limits.position" in validate_manifest(raw, path=path).pending
    limits["position"] = {"joint0": [-0.1, 0.2], "joint1": [-2, 2]}
    assert validate_manifest(raw, path=path).document["limits"] == limits
    limits["position"]["joint0"][0] = -3
    with pytest.raises(ManifestError, match="limits.position.joint0"):
        validate_manifest(raw, path=path)


@pytest.mark.parametrize("ref", ["../outside.preset.yaml", "/file.preset.yaml", "config/runtime.yaml", None])
def test_invalid_preset_path_never_reads_outside_the_project(project, ref):
    path = profile_path(project)
    raw = read_yaml(path)
    raw["robot"]["preset"] = ref
    with pytest.raises(ManifestError, match="robot.preset"):
        validate_manifest(raw, path=path)


def test_symlink_cannot_replace_the_project_preset(project):
    preset = project / "arm.preset.yaml"
    other = preset.rename(project.parent / "other.preset.yaml")
    preset.symlink_to(other)
    with pytest.raises(ManifestError, match="within the project"):
        load_manifest(project)


@pytest.mark.parametrize(("config", "fields", "error"), [
    ("arm.preset.yaml", {"jointNames": ["joint1", "joint1"]}, "jointNames"),
    ("arm.preset.yaml", {"kind": "sensor"}, "robot.preset"),
    ("arm.preset.yaml", {"jointPositionLimits": {"joint0": [2, -2]}}, "jointPositionLimits"),
    ("arm.preset.yaml", {"torqueSpeed": {}}, "torqueSpeed"),
    ("config/runtime.yaml", {"control_hz": True}, "control_hz"),
    ("config/runtime.yaml", {"control_hz": 250}, "command_hz"),
])
def test_invalid_shared_values_do_not_reach_a_device(project, config, fields, error):
    edit(project / config, **fields)
    with pytest.raises(ManifestError, match=error):
        load_manifest(project)


@pytest.mark.parametrize(("field", "value"), [
    ("io.rates.control_hz", 50),
    ("joints.canonical_order", ["joint1", "joint0"]),
    ("conditioning", {"torque_speed": {}}),
    ("conditioning", {"transition": {"from": "measured"}}),
    ("conditioning", {"position_policy": "clamp"}),
    ("conditioning", {"gravity_guard": {}}),
    ("simulation", {"limit_pd_target_to_joint_range": False}),
])
def test_split_profile_has_one_source_for_shared_values(project, field, value):
    path = profile_path(project)
    raw = read_yaml(path)
    node = raw
    *parts, key = field.split(".")
    for part in parts:
        node = node.setdefault(part, {})
    node[key] = value
    with pytest.raises(ManifestError, match=field):
        validate_manifest(raw, path=path)


def test_measured_replay_rejects_a_different_robot_preset_even_with_same_model(project):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    other = project / "other.preset.yaml"
    other.write_bytes((project / "arm.preset.yaml").read_bytes())
    path = profile_path(project)
    raw = read_yaml(path)
    raw["robot"]["preset"] = other.name
    with pytest.raises(AdapterError, match="robot.preset"):
        ReplayController(project, manifest=validate_manifest(raw, path=path))


def test_device_replay_rejects_a_stale_motor_curve(project):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    manifest = load_manifest(project)
    curves = {
        name: {"max_effort": 4, "rated_speed": 2, "no_load_speed": 6}
        for name in ("joint0", "joint1")
    }
    edit(project / "arm.preset.yaml", torqueSpeed=curves)
    with pytest.raises(AdapterError, match="torqueSpeed"):
        ReplayController(project, manifest=manifest)


def test_retained_profile_must_match_the_compiled_range_switch(project):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    manifest = load_manifest(project)
    edit(project / "config/runtime.yaml", limit_pd_target_to_joint_range=False)
    with pytest.raises(AdapterError, match="PD target range"):
        ReplayController(project, manifest=manifest)


def test_project_archive_keeps_the_profile_and_versions_the_calibration(project):
    """botlab-python's project archive carries OMO's device profile untouched,
    and the project digest follows the calibration the profile declares."""
    # The packager takes the standard entry point; the example imports in another order.
    (project / "main.py").write_text(MAIN)
    before = load_project(project)
    declared = ("arm.preset.yaml", "config/runtime.yaml", "config/sim2real.yaml")
    with zipfile.ZipFile(io.BytesIO(create_project_archive(before))) as archive:
        workspace = json.loads(archive.read(WORKSPACE_ARCHIVE_MANIFEST))
        for name in declared:
            assert name in workspace["files"]
            assert archive.read(name) == (project / name).read_bytes()
    assert load_manifest(project).calibration["device_id"] == "demo"
    profile = profile_path(project)
    profile.write_text(profile.read_text().replace("device_id: demo", "device_id: other"))
    assert load_project(project).project_digest != before.project_digest
