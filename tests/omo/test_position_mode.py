"""A PD project driving a generic ROS device that sets its own gains."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
import yaml

from omo._errors import AdapterError, ManifestError
from omo.adapter import load_manifest, validate_manifest
from omo.contract import EFFORT, POSITION_PD
from omo.real.graph import describe
from omo.real.proposals import output_gate
from omo.real.ros_port import require_output
from omo.real.sine import calibration_gains
from tests.omo.conftest import EXAMPLE, ROOT, control
from tests.omo.test_mapped_outputs import FRAME, STAMP, _encode, _split
from tests.omo.test_ros_port import _profile


@pytest.fixture
def position():
    doc = load_manifest(EXAMPLE).document
    del doc["limits"]["gains"]
    command = doc["io"]["joint_command"]
    command["type"] = "sensor_msgs/msg/JointState"
    command["fields"] = dict(stamp="header.stamp", name="name", position="position",
                             velocity="velocity", effort="effort")
    command["units"] = dict(position="rad", velocity="rad/s", effort="Nm")
    return doc


def test_documented_position_example_passes_live_preflight():
    source = (ROOT / "docs/sim2real.md").read_text()
    section = source.split("#### 按字段定义发送内容", 1)[1]
    example = yaml.safe_load(section.split("```yaml", 1)[1].split("```", 1)[0])
    assert "command_modes" not in example["capabilities"]
    assert "units" not in example["io"]["outputs"]["arm"]
    doc = _profile().document
    doc["capabilities"] = example["capabilities"]
    del doc["limits"]["gains"], doc["io"]["joint_command"]
    doc["io"].update(example["io"])
    profile = require_output(validate_manifest(doc), "demo")
    assert _encode(profile)["outputs.arm"] == {
        "header": {"stamp": STAMP}, "name": ["A", "B"], "position": [.2, -.25],
    }


def test_effort_source_depends_on_the_selected_fields(position):
    profile = validate_manifest(position)
    assert profile.controller_modes == (POSITION_PD,)
    assert set(describe(profile)["command_fields"]) == {"position", "velocity", "effort"}
    assert "limits.gains" not in profile.pending
    assert _encode(profile) == {
        "header": {"stamp": STAMP}, "name": ["B", "A"],
        "position": [-.25, .2], "velocity": [.5, .5], "effort": [-.2, -.2],
    }
    direct = control(target_id="demo", mode=EFFORT)
    with pytest.raises(AdapterError, match="unsupported"):
        _encode(profile, direct)

    spec = position["io"]["joint_command"]
    for key in ("position", "velocity"):
        del spec["fields"][key], spec["units"][key]
    profile = validate_manifest(position)
    assert profile.controller_modes == (EFFORT,)
    assert describe(profile)["effort_mode"] is None
    assert _encode(profile, direct) == {
        "header": {"stamp": STAMP}, "name": ["B", "A"], "effort": [1.2, .7],
    }


def test_mapped_position_binds_scalar_and_array_without_gains(position):
    io = position["io"]
    io["outputs"] = {"arm": io.pop("joint_command")}
    specs = _split(position)
    wrist = specs["wrist"]
    del wrist["fields"]["name"]
    wrist["units"].update(position="deg", velocity="deg/s")
    root = specs["root"]
    root["joints"] = [root.pop("joint")]
    for spec in specs.values():
        spec["effort_mode"] = "zero"
    profile = validate_manifest(position)
    assert _encode(profile) == {
        "outputs.wrist": {"header": {"stamp": STAMP}, "position": pytest.approx(math.degrees(-.25)),
                          "velocity": pytest.approx(math.degrees(.5)), "effort": 0.},
        "outputs.root": {"header": {"stamp": STAMP}, "name": ["A"], "position": [.2],
                         "velocity": [.5], "effort": [0.]},
    }
    wrist["fields"]["kp"] = "stiffness"
    with pytest.raises(ManifestError, match="units must match"):
        validate_manifest(position)
    wrist["units"]["kp"] = "Nm/deg"
    position["limits"]["gains"] = {"kp": {"joint1": [0, 25]}}
    packet = _encode(validate_manifest(position))
    assert packet["outputs.wrist"]["stiffness"] == pytest.approx(math.radians(20))
    assert "stiffness" not in packet["outputs.root"]


@pytest.mark.parametrize("field", ["position", "velocity", "effort", "kp", "kd"])
def test_explicit_units_must_match_selected_numeric_fields(position, field):
    spec = position["io"]["joint_command"]
    if field in ("kp", "kd"):
        spec["fields"][field] = field
    else:
        del spec["fields"][field]
    with pytest.raises(ManifestError, match="units must match"):
        validate_manifest(position)


def test_stop_damping_requires_gain_fields(position):
    position["lifecycle"]["on_stop"] = [dict(action="damping", kd=.2, duration_s=.5)]
    with pytest.raises(ManifestError, match="damping requires"):
        validate_manifest(position)


@pytest.mark.parametrize("change", [dict(kp=-1), dict(kd=-.5), dict(tau_min=5, tau_max=-5)])
def test_offline_position_checks_controller_target(position, change):
    (name, target), other = FRAME.targets
    invalid = replace(FRAME, targets=((name, replace(target, **change)), other))
    with pytest.raises(AdapterError, match="gains or torque bounds"):
        _encode(validate_manifest(position), invalid)


def test_gain_bounds_apply_to_sent_gains_and_explicit_limits(position):
    state = SimpleNamespace(joints=[SimpleNamespace(name="joint0")], target_id="demo", generation=1)
    hold = position["behaviors"]["hold"] = dict(mode=POSITION_PD,
                                               kp=dict(joint0=10, joint1=20), kd=dict(joint0=0, joint1=1))
    assert calibration_gains(validate_manifest(position))["kp"] == hold["kp"]
    output_gate(validate_manifest(position), state)
    hold["kp"]["joint0"] = True
    with pytest.raises(AdapterError, match="invalid kp"):
        calibration_gains(validate_manifest(position))
    hold["kp"]["joint0"] = 10
    position["limits"]["gains"] = {"kd": {"joint0": [0, 1]}}
    limits = output_gate(validate_manifest(position), state).joints["joint0"]
    assert limits.kp is None and limits.kd.high == 1
    spec = position["io"]["joint_command"]
    spec["fields"]["kp"] = "stiffness"
    spec["units"]["kp"] = "Nm/rad"
    with pytest.raises(AdapterError, match="limits.gains.kp.joint0"):
        output_gate(validate_manifest(position), state)
    position["limits"]["gains"] = None
    assert "limits.gains" in validate_manifest(position).pending
