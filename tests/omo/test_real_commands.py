"""Pure command mapping with a fictional arm, no ROS graph or hardware."""

import copy
import math
import sys
from dataclasses import replace
from types import SimpleNamespace

import pytest

from omo._errors import AdapterError
from omo.adapter import load_manifest, validate_manifest
from omo.adapter.manifest import ManifestError
from omo.contract import EFFORT, Effort
from omo.real.commands import CommandEncoder, encode_command, fill_command
from tests.omo.conftest import EXAMPLE, control, pd, set_field, stop


@pytest.fixture
def arm():
    doc = load_manifest(EXAMPLE).document
    doc["calibration"]["joints"]["joint1"]["zero_rad"] = -0.125
    doc["io"]["joint_state"]["fields"].update(items="joints")
    doc["io"]["joint_command"].update(
        fields={
            "items": "joints", "name": "name", "position": "position", "velocity": "velocity",
            "effort": "effort", "kp": "stiffness", "kd": "damping", "stamp": "header.stamp",
            "sequence": "header.sequence", "frame_id": "header.frame_id",
            "meas_stamp": "header.meas_stamp",
        },
        units={
            "position": "rad", "velocity": "rad/s", "effort": "Nm",
            "kp": "Nm/rad", "kd": "Nm/(rad/s)",
        },
    )
    state = {
        "header": {
            "stamp": {"sec": 10, "nanosec": 100},
            "sequence": 72, "frame_id": "arm", "meas_stamp": {"sec": 9, "nanosec": 500},
        },
        "joints": [{"name": "B"}, {"name": "A"}],
    }
    frame = control(target_id="demo", targets=(
        ("joint0", pd(0.1, dq_des=0.5, tau_ff=-0.2)),
        ("joint1", pd(0.25, kp=20, kd=0.8, dq_des=-0.5, tau_ff=0.2)),
    ))
    return SimpleNamespace(
        doc=doc, frame=frame, state=state,
        args={"joint_state": state, "stamp": {"sec": 10, "nanosec": 800}, "sequence": 0},
        spec=doc["io"]["joint_command"],
    )


def encode(arm):
    return encode_command(validate_manifest(arm.doc), arm.frame, **arm.args)


@pytest.mark.parametrize("mode", ["pd_error", None, "pd", "", False, 1, [], {}])
def test_unknown_effort_mode_fails_during_manifest_validation(arm, mode):
    arm.spec["effort_mode"] = mode
    with pytest.raises(ManifestError, match=r"io\.joint_command\.effort_mode"):
        validate_manifest(arm.doc)


def test_zero_suppresses_nonzero_feedforward_without_needing_sensor_values(arm):
    arm.spec["effort_mode"] = "zero"
    assert [row["effort"] for row in encode(arm)["joints"]] == [0.0, 0.0]


def test_nested_pd_uses_state_order_and_separate_wire_header(arm):
    original = copy.deepcopy(arm)
    values = encode(arm)
    assert arm == original
    assert values == {
        "header": {
            "stamp": {"sec": 10, "nanosec": 800}, "sequence": 0,
            "frame_id": "arm", "meas_stamp": {"sec": 9, "nanosec": 500},
        },
        "joints": [
            {"name": "B", "position": -0.375, "velocity": 0.5, "effort": -0.2,
             "stiffness": 20.0, "damping": 0.8},
            {"name": "A", "position": 0.2, "velocity": 0.5, "effort": -0.2,
             "stiffness": 10.0, "damping": 0.5},
        ],
    }
    values["header"]["meas_stamp"]["sec"] = 42
    values["header"]["stamp"]["nanosec"] = 0
    assert arm == original


def test_parallel_arrays_with_independent_angles_and_gain_units(arm):
    arm.doc["io"]["joint_state"]["fields"] = {"name": "sensors.ids"}
    arm.args["joint_state"] = {"sensors": {"ids": ["A", "B"]}}
    arm.spec["fields"] = {
        "name": "cmd.names", "position": "cmd.pos", "velocity": "cmd.vel",
        "effort": "cmd.tau", "kp": "cmd.p", "kd": "cmd.d",
    }
    arm.spec["units"].update(position="deg", velocity="deg/s", kp="Nm/deg", kd="Nm/(deg/s)")
    assert encode(arm) == {"cmd": {
        "names": ["A", "B"], "tau": [-0.2, -0.2],
        "pos": pytest.approx([math.degrees(0.2), math.degrees(-0.375)]),
        "vel": pytest.approx([math.degrees(0.5)] * 2),
        "p": pytest.approx([math.radians(10), math.radians(20)]),
        "d": pytest.approx([math.radians(0.5), math.radians(0.8)]),
    }}


def test_nested_state_to_parallel_effort_never_synthesizes_pd(arm):
    arm.frame = control(target_id="demo", mode=EFFORT)
    arm.spec["fields"] = {"name": "ids", "effort": "targets.tau"}
    arm.spec["units"] = {"effort": "Nm"}
    assert encode(arm) == {"ids": ["B", "A"], "targets": {"tau": [1.2, 0.7]}}


def test_nested_effort_and_custom_header_paths_preserve_zero_measurement(arm):
    arm.frame = control(target_id="demo", mode=EFFORT)
    arm.doc["io"]["joint_state"]["fields"].update(
        frame_id="src.id", meas_stamp="src.measured",
    )
    arm.state["src"] = {"id": "tool", "measured": {"sec": 0, "nanosec": 0}}
    arm.spec["fields"].update(items="data.rows", effort="motor.tau")
    for key in ("position", "velocity", "kp", "kd"):
        del arm.spec["fields"][key], arm.spec["units"][key]
    values = encode(arm)
    assert values["header"]["meas_stamp"] == {"sec": 0, "nanosec": 0}
    assert values["header"]["frame_id"] == "tool"
    assert values["data"]["rows"] == [
        {"name": "B", "motor": {"tau": 1.2}}, {"name": "A", "motor": {"tau": 0.7}},
    ]


def test_parallel_state_to_item_command_uses_current_order_on_each_call(arm):
    arm.doc["io"]["joint_state"]["fields"] = {"name": "labels"}
    arm.state["labels"] = ["A", "B"]
    first = encode(arm)
    arm.state["labels"].reverse()
    arm.args["sequence"] += 1
    second = encode(arm)
    assert first["joints"] == second["joints"][::-1]
    assert second["header"]["sequence"] == 1


def test_prepared_encoder_reuses_mapping_but_reads_each_frame_and_vendor_order(arm, monkeypatch):
    arm.spec["units"].update(position="deg", kp="Nm/deg")
    encoder = CommandEncoder(validate_manifest(arm.doc))
    encoder.prepare(arm.frame.target_id, arm.frame.mode)
    monkeypatch.setattr("omo.real.commands._mapping", lambda *_: pytest.fail("mapping rebuilt during send"))
    first = encoder(arm.frame, **arm.args)
    saved = copy.deepcopy(first)
    assert first["joints"][0]["position"] == pytest.approx(math.degrees(-.375))
    assert first["joints"][0]["stiffness"] == pytest.approx(math.radians(20))

    frame = replace(arm.frame, targets=(("joint1", pd(.5)), ("joint0", pd(.3))))
    arm.args["stamp"]["nanosec"] = 900
    arm.args["sequence"] = 1
    arm.state["header"]["meas_stamp"]["nanosec"] = 600
    second = encoder(frame, **arm.args)
    assert second["header"]["stamp"]["nanosec"] == 900
    assert second["header"]["meas_stamp"]["nanosec"] == 600
    assert second["header"]["sequence"] == 1
    assert [j["position"] for j in second["joints"]] == pytest.approx(
        [math.degrees(-.625), math.degrees(.4)])
    arm.state["joints"].reverse()
    assert encoder(frame, **arm.args)["joints"] == second["joints"][::-1]
    assert first == saved


@pytest.mark.parametrize("bad", ["duplicate", "target", "stamp", "device"])
def test_cached_layout_rejects_invalid_input_and_recovers(arm, bad):
    encoder = CommandEncoder(validate_manifest(arm.doc))
    first = encoder(arm.frame, **arm.args)
    args = copy.deepcopy(arm.args)
    frame = arm.frame
    if bad == "duplicate":
        args["joint_state"]["joints"][0]["name"] = "A"
    elif bad == "target":
        frame = replace(frame, targets=frame.targets[:1])
    elif bad == "stamp":
        args["joint_state"]["header"]["meas_stamp"]["nanosec"] = 10**9
    else:
        frame = replace(frame, target_id="other")
    with pytest.raises(AdapterError):
        encoder(frame, **args)
    assert encoder(arm.frame, **arm.args) == first


@pytest.mark.parametrize(("field", "value", "error"), [
    ("calibration", None, "calibration"),
    ("calibration.imu.gyro_bias_rad_s", None, "calibration"),
    ("calibration.device_id", "different", "device_id"),
    ("joints.command_space", "motor", "identity"),
    ("joints.state_space", "motor", "identity"),
    ("joints.transmission_plugin", "unknown", "identity"),
])
def test_invalid_contract_is_not_mapped(arm, field, value, error):
    set_field(arm.doc, field, value)
    with pytest.raises(AdapterError, match=error):
        encode(arm)


@pytest.mark.parametrize(("field", "value", "error"), [
    ("io.joint_command.fields.kp", "position", "conflicting"),
    ("io.joint_command.fields.frame_id", "header.stamp.sec", "conflicting"),
    ("io.joint_command.fields.kd", "invalid..path", "field path"),
    ("io.joint_command.fields.stamp", "__class__.stamp", "field path"),
    ("io.joint_command.fields.unknown", "extra", "unknown"),
    ("io.joint_command.units.kp", "Nm", "unit"),
    ("io.joint_command.units.kd", "Nm/deg", "unit"),
    ("io.joint_command.units.effort", "N", "Nm"),
    ("io.joint_command.units.position", "turns", "unit"),
    ("io.joint_command.units.velocity", "rpm", "unit"),
])
def test_invalid_command_layout_fails_during_manifest_validation(arm, field, value, error):
    set_field(arm.doc, field, value)
    with pytest.raises(ManifestError, match=error):
        validate_manifest(arm.doc)


def test_effort_and_pd_targets_must_match_declared_numeric_fields(arm):
    frame = arm.frame
    arm.frame = control(target_id="demo", mode=EFFORT)
    with pytest.raises(AdapterError, match="unsupported"):
        encode(arm)
    arm.frame = frame
    arm.spec.update(fields={"name": "ids", "effort": "tau"}, units={"effort": "Nm"})
    with pytest.raises(AdapterError, match="unsupported"):
        encode(arm)


@pytest.mark.parametrize("omitted", ["name", "effort", "position", "velocity", "kp", "kd"])
def test_pd_sends_only_declared_fields(arm, omitted):
    expected = encode(arm)
    path = arm.spec["fields"].pop(omitted)
    if omitted != "name":
        with pytest.raises(ManifestError, match="units"):
            validate_manifest(arm.doc)
        del arm.spec["units"][omitted]
    for row in expected["joints"]:
        del row[path]
    assert encode(arm) == expected


@pytest.mark.parametrize("bad", ["duplicate", "extra", "missing", "wrong_names", "no_measurement"])
def test_state_must_identify_the_exact_vendor_set_and_declared_metadata(arm, bad):
    if bad == "duplicate":
        arm.state["joints"][0]["name"] = "A"
    elif bad == "extra":
        arm.state["joints"].append({"name": "C"})
    elif bad == "missing":
        arm.state["joints"].pop()
    elif bad == "wrong_names":
        arm.state["joints"] = [{"name": "joint1"}, {"name": "joint0"}]
    else:
        del arm.state["header"]["meas_stamp"]
    with pytest.raises(AdapterError, match="vendor joints|meas_stamp"):
        encode(arm)


@pytest.mark.parametrize("targets", [
    (("joint0", pd()),), (("joint0", pd()), ("joint0", pd())),
    (("joint0", pd()), ("jointX", pd())), (("joint0", Effort(1.0)), ("joint1", pd())),
    (("joint0", pd(kp=-1)), ("joint1", pd())),
    (("joint0", pd(tau_min=9)), ("joint1", pd())),
    (("joint0", pd(tau_ff=float("nan"))), ("joint1", pd())),
])
def test_invalid_targets_are_rejected(arm, targets):
    arm.frame = replace(arm.frame, targets=targets)
    with pytest.raises(AdapterError):
        encode(arm)


def test_stop_never_encoded_as_a_joint_command(arm):
    arm.frame = stop(target_id="demo")
    with pytest.raises(AdapterError, match="STOP"):
        encode(arm)


def test_overflow_in_converted_position_is_rejected(arm):
    arm.spec["units"]["position"] = "deg"
    arm.frame = replace(arm.frame, targets=(("joint0", pd(1e308)), ("joint1", pd())))
    with pytest.raises(AdapterError, match="finite number"):
        encode(arm)


@pytest.mark.parametrize(("path", "value"), [
    ("stamp.sec", True), ("stamp.nanosec", 10**9),
    ("sequence", -1), ("sequence", 2**32), ("sequence", False),
    ("joint_state.header.meas_stamp.nanosec", -1), ("joint_state.header.frame_id", 42),
])
def test_malformed_headers_are_rejected(arm, path, value):
    set_field(arm.args, path, value)
    with pytest.raises(AdapterError):
        encode(arm)


def test_fill_only_touches_the_supplied_message(arm):
    values = encode(arm)
    message = SimpleNamespace()

    def populate(target, data):
        target.header = SimpleNamespace(**data["header"])
        target.joints = [SimpleNamespace(**item) for item in data["joints"]]

    assert fill_command(message, values, set_message_fields=populate) is message
    assert message.header.sequence == 0
    assert message.joints[0].name == "B"
    assert message.joints[1].effort == -0.2

    def reject(target, data):
        raise AttributeError("unknown field")

    with pytest.raises(AdapterError, match="unknown field"):
        fill_command(message, values, set_message_fields=reject)


def test_ros_setter_is_imported_only_when_requested(monkeypatch, arm):
    called = []
    fake = SimpleNamespace(set_message_fields=lambda msg, data: called.append((msg, data)))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.set_message", fake)
    message = SimpleNamespace()
    values = encode(arm)
    assert called == []
    assert fill_command(message, values) is message
    assert called == [(message, values)]
