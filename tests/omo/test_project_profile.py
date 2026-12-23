"""Bind device declarations to local and deployed BotLab project resources."""
import hashlib
import io
import json
import zipfile
from shutil import copytree, ignore_patterns

import pytest
import yaml
from botlab._project import load_project
from botlab._release import WORKSPACE_ARCHIVE_MANIFEST, create_project_archive

from omo._errors import AdapterError, ManifestError
from omo.adapter import MANIFEST_PATH, load_manifest, validate_manifest
from omo.adapter.manifest import read_yaml
from omo.manage import Refused, _read_archive, pack_archive
from omo.replay import ReplayController
from tests.omo.conftest import EXAMPLE, direct_document, profile_path
from tests.omo.deployment_fixture import deployment_files

ROBOT = {"model": "assets/robot.xml", "preset": "arm.preset.yaml", "control_hz": 50}
CURVES = {
    name: {"max_effort": 4, "rated_speed": 2, "no_load_speed": 6}
    for name in ("joint1", "joint0")
}


@pytest.fixture
def project(tmp_path):
    return copytree(EXAMPLE, tmp_path / "arm", ignore=ignore_patterns("__pycache__", ".omo"))


def edit(path, **fields):
    data = read_yaml(path)
    data.update(fields)
    path.write_text(yaml.safe_dump(data))


def edit_limits(project, **limits):
    path = project / "arm.preset.yaml"
    edit(path, limits={**read_yaml(path)["limits"], **limits})


def write_metadata(project, data):
    path = project / ".omo/robot.json"
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(data))


@pytest.mark.parametrize("compiled", [True, False])
def test_profile_only_extracts_bound_resources_in_any_order(tmp_path, compiled):
    files = dict(deployment_files(direct_document()))
    preset = "assets/bench/arm.preset.yaml"
    files[preset] = files.pop("arm.preset.yaml")
    unused = [("unused.preset.yaml", b"unused"), ("policy.onnx", b"unused")]
    if compiled:
        files[".omo/robot.json"] = json.dumps({**ROBOT, "preset": preset}).encode()
        unused.append(("controller.py", b"raise AssertionError('must not run')"))
    else:
        del files[".omo/robot.json"]
        files["config/runtime.yaml"] = (EXAMPLE / "config/runtime.yaml").read_bytes()
        files["controller.py"] = (
            "raise AssertionError('must not run')\n"
            f"robot = Robot('assets/robot.xml', preset={preset!r})\n"
        ).encode()
    folder = tmp_path / "profile"
    archive = pack_archive([*unused, *reversed(files.items())])
    _read_archive(io.BytesIO(archive), folder, profile_only=True)
    manifest = load_manifest(folder)
    assert manifest.preset == preset
    assert manifest.document["io"]["rates"]["control_hz"] == 50
    assert {p.relative_to(folder).as_posix() for p in folder.rglob("*") if p.is_file()} == set(files)


def test_profile_only_validates_even_skipped_archive_members_before_extraction(tmp_path):
    files = deployment_files(direct_document())
    data = pack_archive([*files, ("unused", b""), ("unused", b"")])
    with pytest.raises(Refused, match="two files"):
        _read_archive(io.BytesIO(data), tmp_path, profile_only=True)
    assert not list(tmp_path.iterdir())


def test_hil_only_profile_never_needs_robot_resources(tmp_path):
    files = [("controller.py", b"raise AssertionError('must not run')"),
             (".omo/robot.json", b"malformed"), ("config/sim2real.yaml", b"inference: {ort_threads: 2}")]
    _read_archive(io.BytesIO(pack_archive(files)), tmp_path, profile_only=True)
    assert [p.name for p in tmp_path.rglob("*") if p.is_file()] == ["sim2real.yaml"]


def test_profile_resolves_static_robot_without_importing_controller_or_mutating_source(project):
    (project / "controller.py").write_text(
        "from botlab import Robot as Arm\n"
        "raise AssertionError('must not run')\n"
        "MODEL = 'assets/robot.xml'\n"
        "PRESET = 'arm.preset.yaml'\n"
        "robot = Arm(source=MODEL, preset=PRESET)\n"
    )
    edit(project / "config/runtime.yaml", control_hz=25, transition_s=0.4)
    edit_limits(project, torqueSpeed=CURVES)
    edit(project / "arm.preset.yaml", defaultJointPositions=[-0.3, 0.2], kd=0.5)
    path = profile_path(project)
    raw = read_yaml(path)
    manifest = validate_manifest(raw, path=path)
    assert manifest == load_manifest(project) == load_manifest(path)
    assert manifest.preset == "arm.preset.yaml"
    doc = manifest.document
    model = project / "assets/robot.xml"
    assert doc["robot"]["model_asset"] == {
        "path": "assets/robot.xml", "sha256": hashlib.sha256(model.read_bytes()).hexdigest(),
    }
    assert doc["io"]["rates"] == {"control_hz": 25, "command_hz": 200}
    assert doc["joints"]["canonical_order"] == ["joint0", "joint1"]
    assert manifest.control.limit_pd_target_to_joint_range is True
    assert manifest.control.torque_speed["joint0"].max_effort == 4
    assert manifest.control.preset_gains == {
        "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": 0.5, "joint1": 0.5},
    }
    assert doc["limits"]["position"] == {"joint0": [-2, 2], "joint1": [-2, 2]}
    assert doc["limits"]["effort"] == {"joint0": [-5, 5], "joint1": [-7, 7]}
    assert raw == read_yaml(path)
    assert set(raw) == {"io", "lifecycle", "calibration"}


def test_device_yaml_cannot_resolve_resources_without_a_project_path():
    with pytest.raises(ManifestError, match="config/sim2real.yaml"):
        validate_manifest(read_yaml(EXAMPLE / MANIFEST_PATH))


@pytest.mark.parametrize("declaration", [
    "raise AssertionError('must not run')",
    "robot = Robot(resolve_model(), preset='arm.preset.yaml')",
    "robot = Robot('assets/robot.xml', preset=find_preset())",
    "one = Robot('assets/robot.xml', preset='arm.preset.yaml')\n"
    "two = Robot('assets/robot.xml', preset='arm.preset.yaml')",
])
def test_unknown_or_ambiguous_robot_needs_compiled_metadata(project, declaration):
    (project / "controller.py").write_text(declaration)
    with pytest.raises(ManifestError, match=r"controller\.py.*\.omo/robot\.json"):
        load_manifest(project)
    write_metadata(project, ROBOT)
    assert load_manifest(project).document == load_manifest(EXAMPLE).document


@pytest.mark.parametrize("data", [
    {"model": "assets/robot.xml", "preset": "arm.preset.yaml"},
    {**ROBOT, "extra": True}, {**ROBOT, "control_hz": True}, {**ROBOT, "control_hz": 0},
    {**ROBOT, "control_hz": 25},
])
def test_invalid_or_stale_compiled_metadata_cannot_fall_back_to_controller(project, data):
    write_metadata(project, data)
    with pytest.raises(ManifestError, match="control_hz"):
        load_manifest(project)


@pytest.mark.parametrize(("key", "ref"), [
    ("preset", "../outside.preset.yaml"), ("preset", "/file.preset.yaml"),
    ("preset", "config/runtime.yaml"), ("preset", None),
    ("model", "assets/../robot.xml"), ("model", "/tmp/robot.xml"),
    ("model", "C:\\robot.xml"), ("model", "assets//robot.xml"), ("model", ""),
])
def test_model_and_preset_paths_must_stay_in_the_project(project, key, ref):
    write_metadata(project, {**ROBOT, key: ref})
    with pytest.raises(ManifestError, match=rf"robot\.{key}"):
        load_manifest(project)


@pytest.mark.parametrize("name", [
    "controller.py", "arm.preset.yaml", "assets/robot.xml", "config/runtime.yaml", ".omo/robot.json",
])
def test_symlink_cannot_redirect_a_project_resource_outside_the_project(project, name):
    if name == ".omo/robot.json":
        write_metadata(project, ROBOT)
    resource = project / name
    other = resource.rename(project.parent / resource.name)
    resource.symlink_to(other)
    with pytest.raises(ManifestError, match="within the project"):
        load_manifest(project)


def test_limits_are_only_taken_from_the_preset_and_missing_values_stay_pending(project):
    preset = project / "arm.preset.yaml"
    limits = read_yaml(preset)["limits"]
    del limits["position"]
    edit(preset, limits=limits)
    assert load_manifest(project).pending == ("limits.position",)
    edit_limits(project, position={"joint0": [-0.1, 0.2], "joint1": [-2, 2]})
    manifest = load_manifest(project)
    assert manifest.ready
    assert manifest.document["limits"]["position"]["joint0"] == [-0.1, 0.2]
    edit(profile_path(project), limits={"position": [-0.05, 0.05]})
    with pytest.raises(ManifestError, match=r"unknown field 'limits'.*preset.yaml"):
        load_manifest(project)


@pytest.mark.parametrize("gain", ["kp", "kd"])
def test_only_transmitted_gains_require_limits(project, gain):
    gains = read_yaml(project / "arm.preset.yaml")["limits"]["gains"]
    del gains[gain]
    edit_limits(project, gains=gains)
    assert load_manifest(project).output_pending == (f"limits.gains.{gain}",)
    path = profile_path(project)
    source = read_yaml(path)
    motors = source["io"]["outputs"]["motors"]
    del motors["fields"][gain], motors["units"][gain]
    assert validate_manifest(source, path=path).ready


@pytest.mark.parametrize(("config", "fields", "error"), [
    ("arm.preset.yaml", {"jointNames": ["joint1", "joint1"]}, "jointNames"),
    ("arm.preset.yaml", {"actionDimension": 3}, "jointNames"),
    ("arm.preset.yaml", {"kind": "sensor"}, "robot.preset"),
    ("arm.preset.yaml", {"limits": {"position": [2, -2]}}, "limits.position"),
    ("arm.preset.yaml", {"limits": {"effort": {"joint0": [-3, 3]}}}, "jointNames"),
    ("arm.preset.yaml", {"limits": {"torqueSpeed": {}}}, "torqueSpeed"),
    ("arm.preset.yaml", {"limits": {"velocty": [-5, 5]}}, "velocty"),
    ("arm.preset.yaml", {"kp": [10, 26]}, "limits.gains.kp"),
    ("config/runtime.yaml", {"control_hz": True}, "control_hz"),
    ("config/runtime.yaml", {"control_hz": 250}, "command_hz"),
])
def test_invalid_shared_values_do_not_reach_a_device(project, config, fields, error):
    edit(project / config, **fields)
    with pytest.raises(ManifestError, match=error):
        load_manifest(project)


def test_recording_identity_tracks_the_resolved_model_preset_and_device_interface(project):
    initial = load_manifest(project)
    edit_limits(project, velocity=[-4, 4])
    preset = load_manifest(project)
    path = profile_path(project)
    doc = read_yaml(path)
    doc["io"]["outputs"]["motors"]["topic"] = "/bench/alternate"
    path.write_text(yaml.safe_dump(doc))
    interface = load_manifest(project)
    model = project / "assets/robot.xml"
    model.write_bytes(model.read_bytes() + b"\n")
    changed = load_manifest(project)
    assert initial.id == preset.id == interface.id != changed.id
    assert len({initial.version, preset.version, interface.version, changed.version}) == 4
    assert changed.calibration == initial.calibration


def test_replay_rejects_a_profile_from_another_project_or_modified_model(project):
    with pytest.raises(AdapterError, match="belong to the controller project"):
        ReplayController(project, manifest=load_manifest(EXAMPLE))
    manifest = load_manifest(project)
    model = project / "assets/robot.xml"
    model.write_bytes(model.read_bytes() + b"\n")
    with pytest.raises(AdapterError, match="sha256 differs"):
        ReplayController(project, manifest=manifest)


def test_measured_replay_rejects_a_different_robot_preset_even_with_same_model(project):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    manifest = load_manifest(project)
    other = project / "other.preset.yaml"
    other.write_bytes((project / "arm.preset.yaml").read_bytes())
    controller = project / "controller.py"
    controller.write_text(controller.read_text().replace("arm.preset.yaml", other.name))
    with pytest.raises(AdapterError, match="robot.preset"):
        ReplayController(project, manifest=manifest)


@pytest.mark.parametrize(("limits", "problem"), [
    ({"torqueSpeed": CURVES}, "torqueSpeed"), ({"velocity": [-4, 4]}, "limits.velocity"),
])
def test_device_replay_rejects_stale_preset_limits(project, limits, problem):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    manifest = load_manifest(project)
    edit_limits(project, **limits)
    with pytest.raises(AdapterError, match=problem):
        ReplayController(project, manifest=manifest)


def test_retained_profile_must_match_the_compiled_range_switch(project):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    manifest = load_manifest(project)
    edit(project / "config/runtime.yaml", limit_pd_target_to_joint_range=False)
    with pytest.raises(AdapterError, match="PD target range"):
        ReplayController(project, manifest=manifest)


def test_project_archive_keeps_the_profile_and_versions_the_calibration(project):
    before = load_project(project)
    declared = ("controller.py", "arm.preset.yaml", "config/runtime.yaml", "config/sim2real.yaml")
    with zipfile.ZipFile(io.BytesIO(create_project_archive(before))) as archive:
        workspace = json.loads(archive.read(WORKSPACE_ARCHIVE_MANIFEST))
        assert "assets/robot.xml" in workspace["assetPaths"]
        assert archive.read("assets/robot.xml") == (project / "assets/robot.xml").read_bytes()
        for name in declared:
            assert name in workspace["files"]
            assert archive.read(name) == (project / name).read_bytes()
    assert load_manifest(project).calibration["device_id"] == "demo"
    profile = profile_path(project)
    profile.write_text(profile.read_text().replace("device_id: demo", "device_id: other"))
    assert load_project(project).project_digest != before.project_digest
