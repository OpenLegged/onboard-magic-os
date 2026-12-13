"""Every schema field is required, an unverified value is explicit, and nothing is defaulted."""
import re

import pytest
import yaml

from omo.adapter.manifest import SCHEMA, ManifestError, load_manifest, validate_manifest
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


def test_template_lists_every_schema_field_and_no_value():
    manifest = load_manifest(TEMPLATE)
    assert set(manifest.pending) == schema_paths(SCHEMA)
    assert {path.split(".")[0] for path in manifest.pending} == set(SCHEMA)
    assert not manifest.ready
    assert manifest.ownership is None
    assert manifest.calibration is None


def test_complete_manifest_is_ready_and_types_its_ownership():
    manifest = validate_manifest(complete_document())
    assert manifest.pending == ()
    assert manifest.ready
    assert manifest.id == "example"
    assert manifest.calibration is manifest.document["calibration"]
    assert manifest.calibration["version"] == "1"
    ownership = manifest.ownership
    assert ownership.acquire.probe == ("count",)
    assert ownership.acquire.settle_timeout_s == 5.0
    assert ownership.release.timeout_s == 10.0
    assert [item.id for item in ownership.writers] == ["vendor_controller", "policy_runtime"]
    assert ownership.writers[0].stop == ("stop", "vendor_controller")
    assert ownership.writers[1].start == ("start", "policy_runtime")


@pytest.mark.parametrize("path", [
    "adapter.id", "robot.model_asset", "io.joint_command", "ownership.acquire.probe",
    "ownership.vendor_writers", "calibration", "calibration.schema", "calibration.version",
    "calibration.device_id", "calibration.joints", "calibration.joints.hip.direction",
    "calibration.joints.knee.zero_rad", "calibration.imu", "calibration.imu.gyro_bias_rad_s",
])
def test_removed_field_is_an_error_not_pending(path):
    document = complete_document()
    remove_field(document, path)
    with pytest.raises(ManifestError, match=re.escape(f"{path}: missing")):
        validate_manifest(document)


def test_null_is_pending_and_withholds_the_typed_ownership():
    document = complete_document()
    set_field(document, "ownership.command_timeout_s", None)
    manifest = validate_manifest(document)
    assert manifest.pending == ("ownership.command_timeout_s",)
    assert not manifest.ready
    assert manifest.ownership is None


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
    ("capabilities.command_modes", "position_pd", "must be a list of non-empty strings"),
    ("limits.position", [1, 2], "must be a mapping"),
    ("ownership.command_timeout_s", 0, "must be a positive number"),
    ("ownership.command_timeout_s", float("inf"), "must be a positive number"),
    ("ownership.acquire.probe", [], "must be a non-empty command"),
    ("ownership.vendor_writers", {"id": "x"}, "must be a list"),
    ("ownership.vendor_writers[0].stop", [], "must be a non-empty command"),
    ("selfcheck", "versions", "must be a list"),
])
def test_wrong_shape_is_an_error(path, value, problem):
    document = complete_document()
    set_field(document, path, value)
    with pytest.raises(ManifestError, match=re.escape(f"{path}: {problem}")):
        validate_manifest(document)


def test_unknown_field_is_an_error():
    document = complete_document()
    document["adapter"]["nickname"] = "dex"
    with pytest.raises(ManifestError, match="adapter: unknown field 'nickname'"):
        validate_manifest(document)


@pytest.mark.parametrize(("change", "message"), [
    (lambda d: set_field(d, "adapter.interface_version", 2), "2 is not supported by this runtime"),
    (lambda d: set_field(d, "capabilities.command_modes", ["torque"]), "unknown command mode 'torque'"),
    (lambda d: set_field(d, "capabilities.command_modes", []), "must name at least one mode"),
    (lambda d: set_field(d, "joints.canonical_order", ["hip", "hip"]), "must not repeat a joint"),
    (lambda d: set_field(d, "joints.vendor_map", {"hip": "Hip"}), "joint without a vendor name 'knee'"),
    (lambda d: set_field(d, "joints.vendor_map", {"hip": "Hip", "knee": "Knee", "toe": "Toe"}),
     "vendor name of an unknown joint 'toe'"),
    (lambda d: set_field(d, "joints.groups", {"legs": ["hip", "toe"]}), "unknown joint 'toe'"),
    (lambda d: set_field(d, "ownership.vendor_writers", [d["ownership"]["vendor_writers"][0]] * 2),
     "must not repeat a writer id"),
])
def test_rules_across_fields(change, message):
    document = complete_document()
    change(document)
    with pytest.raises(ManifestError, match=message):
        validate_manifest(document)


def test_a_writer_that_is_partly_unverified_is_pending():
    document = complete_document()
    set_field(document, "ownership.vendor_writers[1].start", None)
    manifest = validate_manifest(document)
    assert manifest.pending == ("ownership.vendor_writers[1].start",)
    assert manifest.ownership is None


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
    ("ownership: {vendor_writers: null}\nownership: {}\n", "duplicate key 'ownership'"),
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
    assert profile.ownership is not None
    assert not profile.ready


@pytest.mark.parametrize(("path", "value", "problem"), [
    ("calibration", "separate.yaml", "must be a mapping"),
    ("calibration.model", "Example X", "unknown field 'model'"),
    ("calibration.adapter", {"id": "example"}, "unknown field 'adapter'"),
    ("calibration.schema", "omo.calibration.v2", "expected omo.calibration.v1"),
    ("calibration.version", 1, "non-empty string"),
    ("calibration.device_id", " ", "non-empty string"),
    ("calibration.joints", [], "non-empty mapping"),
    ("calibration.joints.hip", None, "must be a mapping"),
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


@pytest.mark.parametrize("extra", [False, True])
def test_calibration_requires_exact_joint_coverage(extra):
    document = complete_document()
    joints = document["calibration"]["joints"]
    if extra:
        joints["toe"] = joints["hip"]
    else:
        del joints["knee"]
    with pytest.raises(ManifestError, match="calibration.joints: must cover exactly"):
        validate_manifest(document)
