"""Strict public Sim2Real YAML and the settings shared by HIL and device sessions."""
import re

import pytest
import yaml

from omo.adapter import (
    CALIBRATION_SCHEMA,
    COMMAND_FIELDS,
    MANIFEST_PATH,
    CommandStep,
    DampingStep,
    Lifecycle,
    load_manifest,
    project_lifecycle,
    validate_manifest,
)
from omo.adapter.manifest import KeyboardTeleop, ManifestError, project_settings, read_yaml
from tests.omo.conftest import (
    EXAMPLE,
    TEMPLATE,
    direct_document,
    profile_path,
    remove_field,
    set_field,
)
from tests.omo.deployment_fixture import write_deployment

ARM_PATH = EXAMPLE / MANIFEST_PATH
DAMPING = {"action": "damping", "kd": 0.75, "duration_s": 0.2}


@pytest.fixture
def arm():
    return read_yaml(ARM_PATH)


def test_arm_example_infers_standard_messages_and_versions_calibration():
    manifest = load_manifest(EXAMPLE)
    assert manifest.ready and not manifest.output_pending
    assert manifest.lifecycle == Lifecycle(25, (), ())
    assert project_lifecycle(ARM_PATH) is None
    assert manifest.calibration["device_id"] == "demo"
    assert manifest.calibration["joints"]["joint0"] == {"direction": 1, "zero_rad": 0.1}
    assert manifest.calibration["schema"] == CALIBRATION_SCHEMA
    assert len(manifest.calibration["version"]) == 64
    io = manifest.document["io"]
    assert io["joint_state"]["fields"] == {
        "stamp": "header.stamp", "name": "name", "position": "position",
        "velocity": "velocity", "effort": "effort",
    }
    assert io["imu"]["fields"]["stamp"] == "header.stamp"
    assert io["imu"]["units"] == {"angular_velocity": "rad/s", "linear_acceleration": "m/s^2"}
    assert io["outputs"]["motors"]["joints"] == ["joint0", "joint1"]
    assert manifest.required_protection == {"sender_watchdog": {}}


def test_template_supports_read_only_then_position_output_without_calibration():
    doc = read_yaml(TEMPLATE)
    readonly = validate_manifest({"io": {"inputs": doc["io"]["inputs"]}}, path=ARM_PATH)
    assert readonly.input_roles == ("joint_state",)
    assert readonly.document["io"]["rates"] == {"control_hz": 50}
    assert readonly.document["joints"]["vendor_map"] == {"joint0": "joint0", "joint1": "joint1"}
    assert set(readonly.pending) == {"io.outputs", "calibration"}
    assert readonly.lifecycle is None
    profile = validate_manifest(doc, path=ARM_PATH)
    assert profile.pending == ("calibration",)
    assert profile.calibration is None
    assert not profile.for_live("demo", calibration=True).output_pending
    assert profile.command_fields == ("position",)
    assert profile.document["io"]["inputs"]["feedback"]["qos"] == {"depth": 1}
    assert profile.document["io"]["outputs"]["targets"]["qos"] == {"depth": 1, "durability": "volatile"}


def test_mapped_example_requires_damping_fields_on_each_joint():
    doc = read_yaml(TEMPLATE.with_name("sim2real-mapped.yaml"))
    profile = validate_manifest(doc, path=ARM_PATH)
    assert profile.ready and profile.input_roles == ("joint_state",)
    assert "imu" not in profile.calibration
    assert profile.document["io"]["inputs"]["pressure"]["field"] == "foot.pressure"
    assert profile.joint_output_fields == {"joint0": set(COMMAND_FIELDS), "joint1": {"position"}}
    doc["lifecycle"]["on_stop"] = [DAMPING]
    with pytest.raises(ManifestError, match="position_pd fields for every joint"):
        validate_manifest(doc, path=ARM_PATH)


def test_input_clocks_cannot_name_an_absent_imu():
    doc = read_yaml(TEMPLATE)
    doc["io"]["clocks"] = {"feedback": "ros", "imu": "ros"}
    with pytest.raises(ManifestError, match=r"io\.clocks"):
        validate_manifest(doc, path=ARM_PATH)


def test_partial_vendor_map_retains_native_names_for_unmapped_joints(arm):
    arm["io"]["vendor_map"] = {"joint0": "A"}
    result = validate_manifest(arm, path=ARM_PATH)
    assert result.document["joints"]["vendor_map"] == {"joint0": "A", "joint1": "joint1"}
    assert arm["io"]["vendor_map"] == {"joint0": "A"}


@pytest.mark.parametrize("vendor", [
    None, [], {"unknown": "A"}, {"joint0": None}, {"joint0": " "},
    {"joint0": "A", "joint1": "A"}, {"joint0": "joint1"},
])
def test_vendor_names_must_be_unambiguous_after_expansion(arm, vendor):
    arm["io"]["vendor_map"] = vendor
    with pytest.raises(ManifestError, match=r"io\.vendor_map"):
        validate_manifest(arm, path=ARM_PATH)


@pytest.mark.parametrize(("field", "value", "problem"), [
    ("io.inputs", {}, "io.inputs"),
    ("io.inputs.joints.node", None, "io.inputs.joints"),
    ("io.inputs.imu.topic", "relative", "io.inputs.imu.topic"),
    ("io.inputs.joints.qos.depth", True, "depth"),
    ("io.outputs.motors.qos.durability", "transient_local", "volatile"),
    ("io.outputs.motors.fields", {}, "io.outputs.motors"),
    ("io.outputs.motors.topic", "/bench/joints", "same endpoint"),
    ("io.services.status.type", "std_msgs/msg/String", "io.services.status.type"),
    ("io.clocks", {"other": "ros"}, "io.clocks"),
    ("io.command_hz", True, "io.command_hz"),
    ("io.command_hz", float("nan"), "io.command_hz"),
    ("io.command_hz", 49, "io.command_hz"),
    ("selfcheck", [{"check": "versions"}], "selfcheck"),
    ("lifecycle", None, "lifecycle"),
    ("sender_watchdog", {}, "sender_watchdog"),
    ("sender_watchdog", {"ttl_s": 0}, "sender_watchdog.ttl_s"),
    ("sender_watchdog", {"health_s": True}, "sender_watchdog.health_s"),
    ("sender_watchdog", {"target_timeout_s": float("inf")}, "sender_watchdog.target_timeout_s"),
])
def test_invalid_public_values_fail_closed(arm, field, value, problem):
    set_field(arm, field, value)
    with pytest.raises(ManifestError, match=re.escape(problem)):
        validate_manifest(arm, path=ARM_PATH)


@pytest.mark.parametrize("value", [".nan", "2026-01-01"])
def test_invalid_field_values_report_manifest_errors_before_handoff(arm, value):
    arm["io"]["outputs"]["motors"]["fields"]["position"] = yaml.safe_load(value)
    with pytest.raises(ManifestError):
        validate_manifest(arm, path=ARM_PATH)


@pytest.mark.parametrize("field", [
    "io.inputs", "io.command_hz", "io.outputs.motors.fields", "lifecycle.on_start",
    "lifecycle.on_stop", "calibration.device_id",
])
def test_missing_required_fields_are_errors(arm, field):
    remove_field(arm, field)
    with pytest.raises(ManifestError, match=re.escape(field.rsplit(".", 1)[-1])):
        validate_manifest(arm, path=ARM_PATH)


@pytest.mark.parametrize("key", [
    "adapter", "robot", "joints", "capabilities", "limits", "behaviors", "protection",
    "ownership", "conditioning", "simulation", "io.joint_state", "io.imu", "io.joint_command",
    "io.rates", "io.freshness", "io.qos", "calibration.schema", "calibration.version",
])
def test_legacy_keys_rejected_even_when_null_before_project_lookup(tmp_path, arm, key):
    set_field(arm, key, None)
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump(arm))
    for reader in (project_settings, load_manifest):
        with pytest.raises(ManifestError, match=re.escape(f"unknown field '{key}'")):
            reader(path)


def test_collects_typos_with_source_lines_and_suggestions_before_project_lookup(tmp_path):
    path = profile_path(tmp_path)
    path.write_text(
        "io:\n"
        "  comand_hz: 200\n"
        "  inputs:\n"
        "    joints:\n"
        "      qos: {reliabilty: reliable}\n"
        "  outputs:\n"
        "    motors:\n"
        "      fields: {positon: q}\n"
        "lifecycle:\n"
        "  on_start: [{comand: [down]}]\n"
        "  on_stop: []\n"
        "calibration:\n"
        "  joints:\n"
        "    joint0: {direcion: 1}\n"
    )
    for reader in (load_manifest, project_settings):
        with pytest.raises(ManifestError) as error:
            reader(path)
        messages = str(error.value).splitlines()
        for line, wrong, right in (
            (2, "io.comand_hz", "io.command_hz"),
            (5, "io.inputs.joints.qos.reliabilty", "io.inputs.joints.qos.reliability"),
            (8, "io.outputs.motors.fields.positon", "io.outputs.motors.fields.position"),
            (10, "lifecycle.on_start[0].comand", "lifecycle.on_start[0].command"),
            (14, "calibration.joints.joint0.direcion", "calibration.joints.joint0.direction"),
        ):
            assert any(f"{path}:{line}:" in msg and f"unknown field '{wrong}'" in msg
                       and f"Did you mean '{right}'?" in msg for msg in messages)


@pytest.mark.parametrize("key", ["ttl_s", "health_s", "target_timeout_s"])
def test_each_sender_watchdog_timeout_is_independent(arm, key):
    arm["sender_watchdog"] = {key: 0.25}
    manifest = validate_manifest(arm, path=ARM_PATH)
    assert manifest.ready
    assert manifest.for_live("demo").required_protection == {"sender_watchdog": {key: 0.25}}


@pytest.mark.parametrize(("config", "expected"), [
    ({}, None),
    ({"teleop": {"keyboard": {}}}, KeyboardTeleop()),
    ({"teleop": {"keyboard": {"axes": [], "actions": []}}}, KeyboardTeleop()),
    ({"teleop": {"keyboard": {"axes": ["forward_velocity", "yaw_rate"]}}},
     KeyboardTeleop(axes=("forward_velocity", "yaw_rate"))),
    ({"teleop": {"keyboard": {"actions": ["KeyX", "Digit4", "Space"]}}},
     KeyboardTeleop(actions=("KeyX", "Digit4", "Space"))),
    ({"teleop": {"keyboard": {"axes": ["height"], "actions": ["KeyX"]}}},
     KeyboardTeleop(axes=("height",), actions=("KeyX",))),
])
def test_teleop_settings_distinguish_omitted_from_disabled(tmp_path, arm, config, expected):
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump(config))
    assert project_settings(path).keyboard == expected
    profile = validate_manifest({**arm, **config}, path=ARM_PATH)
    assert profile.ready
    assert profile.for_live("demo").settings.keyboard == expected


@pytest.mark.parametrize(("teleop", "problem"), [
    (None, "teleop"), ([], "teleop"), ({}, "teleop"),
    ({"gamepad": {}}, "teleop.gamepad"),
    ({"keyboard": None}, "teleop.keyboard"),
    ({"keyboard": []}, "teleop.keyboard"),
    ({"keyboard": {"axis": []}}, "teleop.keyboard.axis"),
    ({"keyboard": {"axes": "height"}}, "teleop.keyboard.axes"),
    ({"keyboard": {"actions": None}}, "teleop.keyboard.actions"),
    ({"keyboard": {"axes": ["height", "height"]}}, "teleop.keyboard.axes[1]"),
    ({"keyboard": {"actions": ["KeyX", "KeyX"]}}, "teleop.keyboard.actions[1]"),
    *(({"keyboard": {"axes": [v]}}, "teleop.keyboard.axes[0]")
      for v in (1, False, None, [], {}, "", " ", "height ", " height")),
    *(({"keyboard": {"actions": [v]}}, "teleop.keyboard.actions[0]")
      for v in (None, True, "x", "1", "KeyX ", "KEYX", "KeyInvalid", "Backspace",
                "ControlLeft", "ControlRight", "AltLeft", "AltRight", "MetaLeft", "MetaRight")),
])
def test_teleop_rejects_invalid_entries_with_field_path(tmp_path, arm, teleop, problem):
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump({"teleop": teleop}))
    with pytest.raises(ManifestError, match=re.escape(problem)):
        project_settings(path)
    with pytest.raises(ManifestError, match=re.escape(problem)):
        validate_manifest({**arm, "teleop": teleop}, path=ARM_PATH)


@pytest.mark.parametrize("threads", [1, 4, 64])
@pytest.mark.parametrize("affinity", ["auto", "big", "little"])
def test_inference_only_hil_and_device_share_settings(tmp_path, arm, threads, affinity):
    path = profile_path(tmp_path)
    assert project_settings(path).ort_threads == 1
    assert project_settings(path).cpu_affinity == "auto"
    inference = {"ort_threads": threads, "cpu_affinity": affinity}
    path.write_text(yaml.safe_dump({"inference": inference}))
    settings = project_settings(path)
    assert settings.ort_threads == threads and settings.cpu_affinity == affinity
    assert settings.lifecycle is None
    arm["inference"] = inference
    assert validate_manifest(arm, path=ARM_PATH).settings == settings


@pytest.mark.parametrize(("key", "value"), [
    *(("ort_threads", v) for v in (0, -1, 65, True, 1.0, "2", None, [], {})),
    *(("cpu_affinity", v) for v in (None, True, False, 1, [4, 5], {}, "", "all", "AUTO", "Big", "little ")),
])
def test_invalid_inference_values_rejected_in_both_paths(tmp_path, arm, key, value):
    path = profile_path(tmp_path)
    inference = {"inference": {key: value}}
    path.write_text(yaml.safe_dump(inference))
    with pytest.raises(ManifestError, match=rf"inference\.{key}"):
        project_settings(path)
    with pytest.raises(ManifestError, match=rf"inference\.{key}"):
        validate_manifest({**arm, **inference}, path=ARM_PATH)


@pytest.mark.parametrize("inference", [None, 2, [], {"ort_provider": "other"}, {"ORT_THREADS": 8}])
def test_inference_rejects_invalid_mappings_and_unknown_fields(tmp_path, arm, inference):
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump({"inference": inference}))
    with pytest.raises(ManifestError, match="inference"):
        project_settings(path)
    with pytest.raises(ManifestError, match="inference"):
        validate_manifest({**arm, "inference": inference}, path=ARM_PATH)


def test_empty_lifecycle_needs_no_approval_but_omission_blocks_output(tmp_path):
    path = profile_path(tmp_path)
    assert project_lifecycle(path) is None
    manifest = write_deployment(tmp_path, direct_document())
    assert manifest.lifecycle == Lifecycle(25, (), ())
    assert not manifest.output_pending
    assert project_lifecycle(path) is None
    doc = read_yaml(path)
    del doc["lifecycle"]
    path.write_text(yaml.safe_dump(doc))
    missing = load_manifest(path)
    assert missing.lifecycle is None
    assert missing.output_pending == ("lifecycle",)
    assert project_lifecycle(path) is None


def test_command_only_hil_and_device_approve_the_same_frozen_ordered_arguments(tmp_path, arm):
    path = profile_path(tmp_path)
    plan = {
        "command_timeout_s": 2,
        "on_start": [{"command": ["down", "mc"]}, {"command": ["app", "arg with spaces", "$HOME"]}],
        "on_stop": [{"command": ["up", "policy_runtime"]}, {"command": ["up", "mc"]}],
    }
    path.write_text(yaml.safe_dump({"lifecycle": plan}))
    manifest = validate_manifest({**arm, "lifecycle": plan}, path=ARM_PATH)
    plan["on_start"][0]["command"].clear()
    assert manifest.lifecycle == project_lifecycle(path) == Lifecycle(
        2, (CommandStep(("down", "mc")), CommandStep(("app", "arg with spaces", "$HOME"))),
        (CommandStep(("up", "policy_runtime")), CommandStep(("up", "mc"))),
    )


@pytest.mark.parametrize("change", [
    {"command_timeout_s": None}, {"command_timeout_s": True}, {"command_timeout_s": 0},
    {"command_timeout_s": float("inf")}, {"on_start": None}, {"on_start": {"id": "x"}},
    {"on_start": [{"command": None}]}, {"on_start": [{"command": "run a command"}]},
    {"on_start": [{"command": ["run", "a\0b"]}]}, {"on_start": [DAMPING]},
    {"on_stop": [{"command": []}]}, {"on_stop": [DAMPING, DAMPING]},
    {"on_stop": [{"command": ["up"]}, DAMPING]},
    {"on_stop": [{**DAMPING, "kd": False}]}, {"on_stop": [{**DAMPING, "kd": float("inf")}]},
    {"on_stop": [{**DAMPING, "kd": 0}]}, {"on_stop": [{**DAMPING, "duration_s": -0.1}]},
    {"on_stop": [{**DAMPING, "duration_s": 2.1}]}, {"on_stop": [{**DAMPING, "unknown": 0}]},
    {"on_stop": [{**DAMPING, "command": ["up"]}]}, {"on_stop": [{"action": "damping"}]},
    {"on_stop": [{"action": "unknown"}]}, {"on_stop": [{"command": ["up"], "shell": True}]},
    {"poll_interval_s": 1.0},
])
def test_invalid_plans_fail_closed_in_hil_and_real(tmp_path, arm, change):
    plan = {"command_timeout_s": 2, "on_start": [], "on_stop": [], **change}
    path = profile_path(tmp_path)
    path.write_text(yaml.safe_dump({"lifecycle": plan}))
    with pytest.raises(ManifestError, match="lifecycle"):
        project_lifecycle(path)
    with pytest.raises(ManifestError, match="lifecycle"):
        validate_manifest({**arm, "lifecycle": plan}, path=ARM_PATH)


def test_hil_damping_requires_the_complete_device_output_layout(tmp_path):
    path = profile_path(tmp_path)
    plan = {"on_start": [], "on_stop": [DAMPING]}
    path.write_text(yaml.safe_dump({"lifecycle": plan}))
    with pytest.raises(ManifestError, match="damping requires a device profile"):
        project_lifecycle(path)
    write_deployment(tmp_path, direct_document())
    for missing in COMMAND_FIELDS:
        doc = read_yaml(ARM_PATH)
        doc["lifecycle"] = plan
        motors = doc["io"]["outputs"]["motors"]
        del motors["fields"][missing], motors["units"][missing]
        path.write_text(yaml.safe_dump(doc))
        with pytest.raises(ManifestError, match="position_pd"):
            project_lifecycle(path)


def test_damping_approval_binds_real_output_and_inherited_joint_layout(tmp_path):
    doc = direct_document()
    doc["lifecycle"]["on_stop"] = [DAMPING, {"command": ["up", "mc"]}]
    manifest = write_deployment(tmp_path, doc)
    path = manifest.path
    original = manifest.lifecycle
    assert original == project_lifecycle(path)
    assert original.on_stop == (DampingStep("damping", 0.75, 0.2), CommandStep(("up", "mc")))
    assert original.damping_topic == "/bench/targets"
    assert original.damping_joints == 2
    assert len(original.damping_profile_sha256) == 64

    source = read_yaml(path)
    source["io"]["outputs"]["motors"]["topic"] = "/bench/other"
    path.write_text(yaml.safe_dump(source))
    revised = load_manifest(path).lifecycle
    assert revised == project_lifecycle(path)
    assert revised.damping_topic == "/bench/other"
    assert revised.damping_profile_sha256 != original.damping_profile_sha256

    preset = tmp_path / manifest.preset
    config = read_yaml(preset)
    config["jointNames"].reverse()
    preset.write_text(yaml.safe_dump(config))
    # The native order is now checked even for a fully declared layout.
    # Reorder the corresponding joints and actuator references in the model.
    model = tmp_path / "assets/robot.xml"
    model.write_text(re.sub(r'joint([01])', lambda m: config["jointNames"][int(m[1])], model.read_text()))
    reordered = load_manifest(path).lifecycle
    assert reordered == project_lifecycle(path)
    assert reordered.damping_profile_sha256 != revised.damping_profile_sha256


def test_load_accepts_a_project_or_its_config_file(tmp_path):
    manifest = write_deployment(tmp_path, direct_document())
    (tmp_path / "sim2real.yaml").write_text("broken: []")
    (tmp_path / "config/watch.yaml").write_text("broken: []")
    assert manifest.path == profile_path(tmp_path)
    assert manifest.ready
    assert manifest == load_manifest(tmp_path) == load_manifest(manifest.path)


@pytest.mark.parametrize("other", [
    "sim2real.yaml", "robot_sim2real.yaml", "config/robot_sim2real.yaml",
    "config/metrics.yaml", "other/sim2real.yaml", "robot.preset.yaml",
])
def test_project_profile_has_one_fixed_location(tmp_path, other):
    old = tmp_path / other
    old.parent.mkdir(exist_ok=True)
    old.write_bytes(ARM_PATH.read_bytes())
    with pytest.raises(ManifestError, match=r"config[/\\]sim2real\.yaml"):
        load_manifest(tmp_path)
    with pytest.raises(ManifestError, match=r"config[/\\]sim2real\.yaml"):
        load_manifest(old)


@pytest.mark.parametrize(("text", "message"), [
    ("calibration: {device_id: a, device_id: b}\n", "duplicate key 'device_id'"),
    ("io: {inputs: {joints: {topic: a, topic: b}}}\n", "duplicate key 'topic'"),
    ("lifecycle: {on_start: []}\nlifecycle: {}\n", "duplicate key 'lifecycle'"),
    ("io: {inputs: {state: {fields: {joints: {}, joints: {}}}}}\n", "duplicate key 'joints'"),
    ("io: {inputs: {1: {}}}\n", "keys must be strings"),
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
    broken.write_text("io: [unterminated\n", encoding="utf-8")
    with pytest.raises(ManifestError, match="Invalid YAML"):
        load_manifest(broken)


def test_calibration_version_follows_measurements_independently_of_adapter_identity(arm):
    before = validate_manifest(arm, path=ARM_PATH)
    arm["calibration"]["joints"]["joint0"]["zero_rad"] += 0.01
    after = validate_manifest(arm, path=ARM_PATH)
    assert before.calibration["version"] != after.calibration["version"]
    assert (before.id, before.version) == (after.id, after.version)
    assert set(arm["calibration"]) == {"device_id", "joints", "imu"}


@pytest.mark.parametrize("field", [
    "calibration.joints.joint0.zero_rad", "calibration.joints.joint1.direction",
    "calibration.imu.sensor_to_body_wxyz", "calibration.imu.sensor_to_body_wxyz[0]",
    "calibration.imu.gyro_bias_rad_s[1]", "calibration.imu.accel_bias_m_s2",
])
def test_unmeasured_calibration_is_pending_but_keeps_other_sections_usable(arm, field):
    set_field(arm, field, None)
    profile = validate_manifest(arm, path=ARM_PATH)
    assert profile.pending == (field,)
    assert profile.calibration is None
    assert profile.lifecycle is not None
    assert not profile.ready


@pytest.mark.parametrize(("field", "value", "problem"), [
    ("calibration", "separate.yaml", "expected a mapping"),
    ("calibration.model", "Example X", "unknown field 'calibration.model'"),
    ("calibration.device_id", " ", "calibration.device_id"),
    ("calibration.joints", [], "non-empty mapping"),
    ("calibration.joints.joint0", False, "expected a mapping"),
    ("calibration.joints.joint0.sign", 1, "unknown field 'calibration.joints.joint0.sign'"),
    ("calibration.joints.joint0.direction", True, "must be +1 or -1"),
    ("calibration.joints.joint1.direction", 0, "must be +1 or -1"),
    ("calibration.joints.joint1.zero_rad", float("inf"), "finite number"),
    ("calibration.joints.joint1.zero_rad", 10**400, "finite number"),
    ("calibration.imu", [], "expected a mapping"),
    ("calibration.imu.sensor_to_body_wxyz", [0, 0, 0, 0], "unit quaternion"),
    ("calibration.imu.sensor_to_body_wxyz", [1, 0, 0], "vector of length 4"),
    ("calibration.imu.sensor_to_body_wxyz", [None, float("nan"), 0, 0], "finite number"),
    ("calibration.imu.gyro_bias_rad_s", [0, 0], "vector of length 3"),
    ("calibration.imu.gyro_bias_rad_s[0]", True, "finite number"),
    ("calibration.imu.accel_bias_m_s2[2]", float("-inf"), "finite number"),
    ("calibration.imu.accel_bias_m_s2", "0, 0, 0", "vector of length 3"),
])
def test_rejects_invalid_calibration_even_with_other_fields_pending(arm, field, value, problem):
    del arm["io"]["outputs"]
    set_field(arm, field, value)
    with pytest.raises(ManifestError, match=re.escape(problem)):
        validate_manifest(arm, path=ARM_PATH)


def test_calibration_rejects_unknown_joint_names(arm):
    joints = arm["calibration"]["joints"]
    joints["toe"] = joints["joint0"]
    with pytest.raises(ManifestError, match="calibration.joints: must cover exactly"):
        validate_manifest(arm, path=ARM_PATH)


@pytest.mark.parametrize("field", [
    "calibration.joints", "calibration.joints.joint0.direction", "calibration.joints.joint1.zero_rad",
    "calibration.imu", "calibration.imu.gyro_bias_rad_s",
])
def test_omitted_calibration_field_stays_pending_for_policy(arm, field):
    remove_field(arm, field)
    manifest = validate_manifest(arm, path=ARM_PATH)
    assert manifest.calibration is None
    assert any(k == field or k.startswith(field + ".") for k in manifest.output_pending)
    assert not manifest.for_live("demo", calibration=True).output_pending


def test_omitted_joint_is_identity_without_overwriting_other_joints(arm):
    cal = arm["calibration"]
    del cal["joints"]["joint1"]
    manifest = validate_manifest(arm, path=ARM_PATH)
    effective = manifest.for_live(cal["device_id"], calibration=True)
    assert effective.live_corrections.joint_coordinates == "partial"
    assert effective.calibration["joints"]["joint0"] == cal["joints"]["joint0"]
    assert effective.calibration["joints"]["joint1"] == {"direction": 1, "zero_rad": 0.}
    assert "joint1" not in cal["joints"]
    assert all(v is None for v in manifest.document["calibration"]["joints"]["joint1"].values())
    assert manifest.calibration is None
