"""Device schema and ordered lifecycle validation for HIL and real sessions."""
import re

import pytest
import yaml

from omo.adapter import CommandStep, DampingStep, Lifecycle, project_lifecycle
from omo.adapter.manifest import (
    SCHEMA,
    ManifestError,
    load_manifest,
    project_settings,
    validate_manifest,
)
from tests.omo.conftest import (
    EXAMPLE,
    TEMPLATE,
    complete_document,
    profile_path,
    remove_field,
    set_field,
)


def schema_paths(schema, path=""):
    """Every path a manifest made only of nulls reports as pending."""
    if isinstance(schema, dict):
        return {leaf for key, sub in schema.items()
                for leaf in schema_paths(sub, f"{path}.{key}" if path else key)}
    return {path}


def test_template_lists_every_schema_field_and_no_steps():
    manifest = load_manifest(TEMPLATE)
    assert set(manifest.pending) == schema_paths(SCHEMA)
    assert {path.split(".")[0] for path in manifest.pending} == set(SCHEMA)
    assert not manifest.ready
    assert manifest.lifecycle == Lifecycle(25, (), ())
    assert project_lifecycle(TEMPLATE) is None
    assert manifest.calibration is None


def test_complete_manifest_is_ready_and_types_its_lifecycle():
    manifest = validate_manifest(complete_document())
    assert manifest.pending == ()
    assert manifest.ready
    assert manifest.id == "example"
    assert manifest.calibration is manifest.document["calibration"]
    assert manifest.calibration["version"] == "1"
    assert manifest.lifecycle == Lifecycle(
        2.0, (CommandStep(("down", "mc")), CommandStep(("down", "policy_runtime"))),
        (CommandStep(("up", "policy_runtime")), CommandStep(("up", "mc"))),
    )
    assert manifest.lifecycle.damping is None
    assert "stop_receipt" not in manifest.required_protection


@pytest.mark.parametrize("path", [
    "adapter.id", "robot.model_asset", "io.joint_command", "lifecycle.on_start",
    "lifecycle.on_stop", "calibration.schema",
    "calibration.device_id",
])
def test_removed_field_is_an_error_not_pending(path):
    document = complete_document()
    remove_field(document, path)
    with pytest.raises(ManifestError, match=re.escape(f"{path}: missing")):
        validate_manifest(document)


@pytest.mark.parametrize("legacy", [False, True])
def test_adapter_check_ignores_missing_or_pending_stop_settings(legacy):
    doc = complete_document()
    if legacy:
        doc["protection"]["stop_receipt"] = {"verified": False, "timeout_s": None}
        doc["io"]["services"] = {"stop": {"service": None}}
        doc["io"]["joint_state"]["fields"] = {"stopped": None}
    else:
        del doc["protection"]["stop_receipt"]
    manifest = validate_manifest(doc)
    assert manifest.ready and not manifest.pending
    assert not manifest.output_pending


@pytest.mark.parametrize("threads", [1, 4, 64])
def test_inference_only_hil_and_full_device_profile_share_thread_range(tmp_path, threads):
    path = profile_path(tmp_path)
    assert project_settings(path).ort_threads == 1
    assert project_settings(path).cpu_affinity == "auto"
    inference = {"ort_threads": threads}
    path.write_text(yaml.safe_dump({"inference": inference}))
    assert project_settings(path).ort_threads == threads
    assert project_settings(path).cpu_affinity == "auto"
    assert project_lifecycle(path) is None
    path.write_text(yaml.safe_dump({**complete_document(), "inference": inference}))
    assert load_manifest(path).ready
    assert project_settings(path).ort_threads == threads


@pytest.mark.parametrize("value", [0, -1, 65, True, 1.0, "2", None, [], {}])
def test_invalid_thread_count_rejected_in_both_paths(tmp_path, value):
    path = profile_path(tmp_path)
    doc = {"inference": {"ort_threads": value}}
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError, match=r"inference\.ort_threads"):
        project_settings(path)
    with pytest.raises(ManifestError, match=r"inference\.ort_threads"):
        validate_manifest({**complete_document(), **doc})


@pytest.mark.parametrize("affinity", ["auto", "big", "little"])
def test_cpu_affinity_in_hil_settings_and_device_profiles(tmp_path, affinity):
    path = profile_path(tmp_path)
    doc = {"inference": {"ort_threads": 3, "cpu_affinity": affinity}}
    path.write_text(yaml.safe_dump(doc))
    settings = project_settings(path)
    assert settings.cpu_affinity == affinity and settings.ort_threads == 3
    manifest = validate_manifest({**complete_document(), **doc})
    assert manifest.ready and manifest.document["inference"]["cpu_affinity"] == affinity
    assert manifest.settings.cpu_affinity == affinity and manifest.settings.ort_threads == 3


@pytest.mark.parametrize("value", [None, True, False, 1, [4, 5], {}, "", "all", "AUTO", "Big", "little "])
def test_invalid_cpu_affinity_rejected_in_both_paths(tmp_path, value):
    path = profile_path(tmp_path)
    doc = {"inference": {"cpu_affinity": value}}
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError, match=r"inference\.cpu_affinity"):
        project_settings(path)
    with pytest.raises(ManifestError, match=r"inference\.cpu_affinity"):
        validate_manifest({**complete_document(), **doc})


@pytest.mark.parametrize("inference", [None, 2, [], {"ort_provider": "other"}, {"ORT_THREADS": 8}])
def test_project_inference_rejects_invalid_mappings_and_unknown_fields(inference):
    with pytest.raises(ManifestError, match="inference"):
        validate_manifest({**complete_document(), "inference": inference})


def test_no_steps_need_no_approval(tmp_path):
    document = complete_document()
    path = profile_path(tmp_path)
    assert project_lifecycle(path) is None
    document.pop("lifecycle")
    path.write_text(yaml.safe_dump(document))
    assert load_manifest(path).lifecycle is None
    assert project_lifecycle(path) is None
    document["lifecycle"] = None
    path.write_text(yaml.safe_dump(document))
    assert load_manifest(path).lifecycle is None
    assert project_lifecycle(path) is None
    document["lifecycle"] = {"on_start": [], "on_stop": []}
    path.write_text(yaml.safe_dump(document))
    assert load_manifest(path).lifecycle == Lifecycle(25, (), ())
    assert "stop_receipt" not in load_manifest(path).required_protection
    assert project_lifecycle(path) is None


def test_command_only_hil_uses_the_same_frozen_argv_without_a_device(tmp_path):
    path = profile_path(tmp_path)
    doc = complete_document()
    doc["lifecycle"] = {"on_start": [{"command": ["app", "arg with spaces", "$HOME"]}], "on_stop": []}
    path.write_text(yaml.safe_dump({"lifecycle": doc["lifecycle"]}))
    plan = validate_manifest(doc).lifecycle
    doc["lifecycle"]["on_start"][0]["command"].clear()
    assert plan == project_lifecycle(path) == Lifecycle(25, (CommandStep(("app", "arg with spaces", "$HOME")),), ())


@pytest.mark.parametrize("extra", [
    {"ownership": None}, {"ownership": {"vendor_writers": []}},
    {"behaviors": {"stop": {"mode": "hold_last_target"}}},
])
def test_obsolete_lifecycle_options_cannot_silently_skip_steps(tmp_path, extra):
    doc = {**complete_document(), **extra}
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError, match="no longer supported"):
        project_lifecycle(path)
    with pytest.raises(ManifestError, match="no longer supported"):
        validate_manifest(doc)


@pytest.mark.parametrize("path", [
    "io.joint_command.topic", "behaviors.stop.gains", "selfcheck[0].check",
])
def test_null_inside_a_free_form_value_is_pending(path):
    document = complete_document()
    set_field(document, path, None)
    assert path in validate_manifest(document).pending


def test_nested_io_and_selfcheck_nulls_are_all_reported():
    document = complete_document()
    document["io"]["qos"] = {"imu": None, "joint_state": {"depth": None}}
    document["io"]["imu"]["fields"] = {"orientation": None}
    document["selfcheck"] = [[{"verified": None}]]
    profile = validate_manifest(document)
    assert set(profile.pending) == {
        "io.imu.fields.orientation", "io.qos.imu", "io.qos.joint_state.depth",
        "selfcheck[0][0].verified",
    }
    assert profile.calibration is not None
    assert not profile.ready


def test_a_vendor_name_that_is_not_verified_is_pending():
    document = complete_document()
    set_field(document, "joints.vendor_map.hip", None)
    assert validate_manifest(document).pending == ("joints.vendor_map.hip",)


@pytest.mark.parametrize(("path", "value", "problem"), [
    ("adapter.id", "Example", "must use lower-case"),
    ("adapter.id", "", "must be a non-empty string"),
    ("adapter.interface_version", True, "must be an integer"),
    ("capabilities.sensors", "joint_state", "must be a list of non-empty strings"),
    ("limits.position", [1, 2], "must be a mapping"),
    ("lifecycle.command_timeout_s", 0, "must be a positive number"),
    ("lifecycle.command_timeout_s", float("inf"), "must be a positive number"),
    ("lifecycle.on_start[0].command", [], "must be a non-empty command"),
    ("lifecycle.on_start", {"id": "x"}, "must be a list"),
    ("lifecycle.on_stop[0].command", [], "must be a non-empty command"),
    ("selfcheck", "versions", "must be a list"),
])
def test_wrong_shape_is_an_error(path, value, problem):
    document = complete_document()
    set_field(document, path, value)
    with pytest.raises(ManifestError, match=re.escape(f"{path}: {problem}")):
        validate_manifest(document)


@pytest.mark.parametrize("value", [None, [], ["position"], ["position_pd", "effort"]])
def test_removed_command_modes_are_rejected_even_with_valid_fields(value):
    document = complete_document()
    document["capabilities"]["command_modes"] = value
    with pytest.raises(ManifestError, match="capabilities: unknown field 'command_modes'"):
        validate_manifest(document)


def test_unknown_field_is_an_error():
    document = complete_document()
    document["adapter"]["nickname"] = "dex"
    with pytest.raises(ManifestError, match="adapter: unknown field 'nickname'"):
        validate_manifest(document)


@pytest.mark.parametrize(("change", "message"), [
    (lambda d: set_field(d, "adapter.interface_version", 2), "2 is not supported by this runtime"),
    (lambda d: set_field(d, "joints.canonical_order", ["hip", "hip"]), "must not repeat a joint"),
    (lambda d: set_field(d, "joints.vendor_map", {"hip": "Hip"}), "joint without a vendor name 'knee'"),
    (lambda d: set_field(d, "joints.vendor_map", {"hip": "Hip", "knee": "Knee", "toe": "Toe"}),
     "vendor name of an unknown joint 'toe'"),
    (lambda d: set_field(d, "joints.groups", {"legs": ["hip", "toe"]}), "unknown joint 'toe'"),
])
def test_rules_across_fields(change, message):
    document = complete_document()
    change(document)
    with pytest.raises(ManifestError, match=message):
        validate_manifest(document)


DAMPING = {"action": "damping", "kd": 1.25, "duration_s": 0.2}


@pytest.mark.parametrize("change", [
    {"command_timeout_s": None}, {"command_timeout_s": True}, {"on_start": None},
    {"on_start": [{"command": None}]}, {"on_start": [{"command": "run a command"}]},
    {"on_start": [{"command": ["run", "a\0b"]}]}, {"on_start": [DAMPING]},
    {"on_stop": [DAMPING, DAMPING]}, {"on_stop": [{"command": ["up"]}, DAMPING]},
    {"on_stop": [{**DAMPING, "kd": False}]}, {"on_stop": [{**DAMPING, "kd": float("inf")}]},
    {"on_stop": [{**DAMPING, "kd": 0}]}, {"on_stop": [{**DAMPING, "duration_s": -0.1}]},
    {"on_stop": [{**DAMPING, "duration_s": 2.1}]}, {"on_stop": [{**DAMPING, "unknown": 0}]},
    {"on_stop": [{**DAMPING, "command": ["up"]}]}, {"on_stop": [{"action": "damping"}]},
    {"on_stop": [{"action": "unknown"}]}, {"on_stop": [{"command": ["up"], "shell": True}]},
    {"poll_interval_s": 1.0},
])
def test_invalid_plans_fail_closed_in_hil_and_real(tmp_path, change):
    doc = complete_document()
    doc["lifecycle"].update(change)
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump({"lifecycle": doc["lifecycle"]}))
    with pytest.raises(ManifestError, match="lifecycle"):
        project_lifecycle(path)
    with pytest.raises(ManifestError, match="lifecycle"):
        validate_manifest(doc)


def test_damping_requires_matching_real_position_pd_profile_even_for_hil(tmp_path):
    doc = complete_document()
    doc["lifecycle"]["on_stop"].insert(0, DAMPING)
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump({"lifecycle": doc["lifecycle"]}))
    with pytest.raises(ManifestError, match="missing"):
        project_lifecycle(path)
    for missing in ("position", "velocity", "effort", "kp", "kd"):
        doc["io"]["joint_command"]["fields"] = {
            k: k for k in ("position", "velocity", "effort", "kp", "kd") if k != missing
        }
        path.write_text(yaml.safe_dump(doc))
        with pytest.raises(ManifestError, match="position_pd"):
            project_lifecycle(path)


def test_damping_has_same_bound_profile_and_receipt_rules_in_hil_and_real(tmp_path):
    doc = complete_document()
    doc["lifecycle"]["on_stop"].insert(0, DAMPING)
    doc["protection"]["stop_receipt"] = None
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump(doc))
    manifest = validate_manifest(doc)
    plan = manifest.lifecycle
    assert plan == project_lifecycle(path)
    assert plan.damping == DampingStep("damping", 1.25, 0.2)
    assert plan.damping_topic == "/example/joint_command"
    assert plan.damping_joints == 2
    assert len(plan.damping_profile_sha256) == 64
    assert "stop_receipt" not in manifest.required_protection
    assert manifest.output_pending == ()
    doc["io"]["services"] = {"stop": {"service": "/stop"}}
    manifest = validate_manifest(doc)
    assert "stop_receipt" not in manifest.required_protection
    assert not manifest.output_pending
    assert manifest.lifecycle.damping_profile_sha256 != plan.damping_profile_sha256


def test_damping_approval_covers_inherited_joint_order(tmp_path):
    path = profile_path(tmp_path)
    doc = yaml.safe_load((EXAMPLE / "config/sim2real.yaml").read_text())
    doc["lifecycle"]["on_stop"] = [DAMPING]
    path.write_text(yaml.safe_dump(doc))
    (tmp_path / "config/runtime.yaml").write_text((EXAMPLE / "config/runtime.yaml").read_text())
    preset = tmp_path / "arm.preset.yaml"
    preset.write_text((EXAMPLE / "arm.preset.yaml").read_text())
    original = load_manifest(path).lifecycle
    assert original == project_lifecycle(path)
    assert original.damping_joints == 2
    cfg = yaml.safe_load(preset.read_text())
    cfg["jointNames"].reverse()
    preset.write_text(yaml.safe_dump(cfg))
    revised = load_manifest(path).lifecycle
    assert revised == project_lifecycle(path)
    assert revised.damping_profile_sha256 != original.damping_profile_sha256


def test_load_accepts_a_project_or_its_config_file(tmp_path):
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump(complete_document()), encoding="utf-8")
    (tmp_path / "sim2real.yaml").write_text("broken: []")
    (tmp_path / "config" / "watch.yaml").write_text("broken: []")
    profile = load_manifest(tmp_path)
    assert profile.path == path
    assert profile.ready
    assert profile == load_manifest(path)


@pytest.mark.parametrize("other", [
    "sim2real.yaml", "robot_sim2real.yaml", "config/robot_sim2real.yaml",
    "config/metrics.yaml", "other/sim2real.yaml", "robot.preset.yaml",
])
def test_project_profile_has_one_fixed_location(tmp_path, other):
    old = tmp_path / other
    old.parent.mkdir(exist_ok=True)
    old.write_text(yaml.safe_dump(complete_document()), encoding="utf-8")
    with pytest.raises(ManifestError, match="config.sim2real.yaml"):
        load_manifest(tmp_path)
    with pytest.raises(ManifestError, match="config.sim2real.yaml"):
        load_manifest(old)


@pytest.mark.parametrize(("text", "message"), [
    ("calibration: {version: '1', version: '2'}\n", "duplicate key 'version'"),
    ("adapter: {id: a, id: b}\n", "duplicate key 'id'"),
    ("lifecycle: {on_start: []}\nlifecycle: {}\n", "duplicate key 'lifecycle'"),
    ("1: {x: y}\nadapter: {id: a}\n", "keys must be strings"),
])
def test_load_rejects_duplicate_and_non_string_keys(tmp_path, text, message):
    path = profile_path(tmp_path)
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ManifestError, match=message):
        load_manifest(path)


def test_load_reports_an_unreadable_or_broken_file(tmp_path):
    with pytest.raises(ManifestError, match="Cannot read adapter manifest"):
        load_manifest(tmp_path)
    broken = profile_path(tmp_path)
    broken.write_text("adapter: [unterminated\n", encoding="utf-8")
    with pytest.raises(ManifestError, match="Invalid YAML"):
        load_manifest(broken)


def test_arm_example_supplies_calibration_without_an_output_grant():
    manifest = load_manifest(EXAMPLE)
    assert manifest.calibration["device_id"] == "demo"
    assert manifest.calibration["joints"]["joint0"] == {"direction": 1, "zero_rad": 0.1}
    assert not manifest.ready


def test_calibration_version_integer_implicit_hash_and_provisional_null():
    doc = complete_document()
    item = doc["calibration"]
    item["version"] = 1
    assert validate_manifest(doc).calibration["version"] == "1"
    assert item["version"] == 1
    del item["version"]
    version = validate_manifest(doc).calibration["version"]
    assert len(version) == 64 and "version" not in item
    item["version"] = "auto"
    assert validate_manifest(doc).calibration["version"] == version
    item["joints"]["hip"]["zero_rad"] += .01
    assert validate_manifest(doc).calibration["version"] != version
    item["version"] = None
    assert validate_manifest(doc).calibration is None
    del doc["calibration"]
    assert validate_manifest(doc).calibration is None


@pytest.mark.parametrize("path", [
    "calibration", "calibration.schema", "calibration.version", "calibration.device_id",
    "calibration.joints.hip.zero_rad", "calibration.joints.knee.direction",
    "calibration.imu.sensor_to_body_wxyz", "calibration.imu.sensor_to_body_wxyz[0]",
    "calibration.imu.gyro_bias_rad_s[1]", "calibration.imu.accel_bias_m_s2",
])
def test_pending_calibration_is_unavailable_but_other_sections_remain_usable(path):
    document = complete_document()
    set_field(document, path, None)
    profile = validate_manifest(document)
    assert profile.pending == (path,)
    assert profile.calibration is None
    assert profile.lifecycle is not None
    assert not profile.ready


@pytest.mark.parametrize(("path", "value", "problem"), [
    ("calibration", "separate.yaml", "must be a mapping"),
    ("calibration.model", "Example X", "unknown field 'model'"),
    ("calibration.adapter", {"id": "example"}, "unknown field 'adapter'"),
    ("calibration.schema", "omo.calibration.v2", "expected omo.calibration.v1"),
    ("calibration.version", True, "non-empty string"),
    ("calibration.device_id", " ", "non-empty string"),
    ("calibration.joints", [], "non-empty mapping"),
    ("calibration.joints.hip", False, "must be a mapping"),
    ("calibration.joints.hip.sign", 1, "unknown field 'sign'"),
    ("calibration.joints.hip.direction", True, "must be +1 or -1"),
    ("calibration.joints.knee.direction", 0, "must be +1 or -1"),
    ("calibration.joints.knee.zero_rad", float("inf"), "finite number"),
    ("calibration.joints.knee.zero_rad", 10**400, "finite number"),
    ("calibration.imu", [], "must be a mapping"),
    ("calibration.imu.sensor_to_body_wxyz", [0, 0, 0, 0], "unit quaternion"),
    ("calibration.imu.sensor_to_body_wxyz", [1, 0, 0], "vector of length 4"),
    ("calibration.imu.sensor_to_body_wxyz", [None, float("nan"), 0, 0], "finite number"),
    ("calibration.imu.gyro_bias_rad_s", [0, 0], "vector of length 3"),
    ("calibration.imu.gyro_bias_rad_s[0]", True, "finite number"),
    ("calibration.imu.accel_bias_m_s2[2]", float("-inf"), "finite number"),
    ("calibration.imu.accel_bias_m_s2", "0, 0, 0", "vector of length 3"),
])
def test_rejects_invalid_calibration_even_with_other_fields_pending(path, value, problem):
    document = complete_document()
    document["protection"]["stop_receipt"] = None
    set_field(document, path, value)
    with pytest.raises(ManifestError, match=re.escape(problem)):
        validate_manifest(document)


def test_calibration_rejects_unknown_joint_names():
    document = complete_document()
    joints = document["calibration"]["joints"]
    joints["toe"] = joints["hip"]
    with pytest.raises(ManifestError, match="calibration.joints: must cover exactly"):
        validate_manifest(document)


@pytest.mark.parametrize("path", [
    "calibration.joints", "calibration.joints.hip.direction", "calibration.joints.knee.zero_rad",
    "calibration.imu", "calibration.imu.gyro_bias_rad_s",
])
def test_omitted_calibration_field_stays_pending_for_policy(path):
    document = complete_document()
    remove_field(document, path)
    manifest = validate_manifest(document)
    assert manifest.calibration is None
    assert any(k == path or k.startswith(path + ".") for k in manifest.output_pending)
    assert not manifest.for_live(document["calibration"]["device_id"], calibration=True).output_pending


def test_omitted_joint_is_identity_without_overwriting_other_joints():
    document = complete_document()
    cal = document["calibration"]
    del cal["joints"]["knee"]
    cal["joints"]["hip"] = {"direction": -1, "zero_rad": .5}
    manifest = validate_manifest(document)
    effective = manifest.for_live(cal["device_id"], calibration=True)
    assert effective.live_corrections.joint_coordinates == "partial"
    assert effective.calibration["joints"]["hip"] == cal["joints"]["hip"]
    assert effective.calibration["joints"]["knee"] == {"direction": 1, "zero_rad": 0.}
    assert "knee" not in cal["joints"]
    assert all(v is None for v in manifest.document["calibration"]["joints"]["knee"].values())
    assert manifest.calibration is None
