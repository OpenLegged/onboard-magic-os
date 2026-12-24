"""Field-driven command contracts, independent of the ROS backend."""

from itertools import combinations
from types import SimpleNamespace

import pytest

from omo._errors import AdapterError, ManifestError
from omo.adapter.manifest import _validate_profile
from omo.contract import EFFORT, POSITION_PD
from omo.real import commands
from omo.real.graph import describe
from omo.real.live import shadow
from omo.real.proposals import output_gate
from omo.real.ros_port import require_output
from omo.real.sine import calibration_gains
from tests.omo.conftest import control, direct_document
from tests.omo.test_mapped_outputs import FRAME, STAMP, STATE, _encode
from tests.omo.test_ros_port import _profile

VALUES = {"position": [-.25, .2], "velocity": [.5, .5], "kp": [20., 10.],
          "kd": [.8, .5], "effort": [-.2, -.2]}
SUBSETS = [keys for n in range(1, len(VALUES) + 1) for keys in combinations(VALUES, n)]


@pytest.fixture
def doc():
    doc = direct_document()
    del doc["io"]["joint_command"]["units"]
    return doc


@pytest.mark.parametrize("columns", SUBSETS)
@pytest.mark.parametrize("named", [True, False])
def test_exact_columns_are_selected(doc, columns, named):
    fields = {key: "cmd." + key for key in columns}
    expected = {key: VALUES[key] for key in columns}
    frame = FRAME
    if columns == ("effort",):
        frame = control(target_id="demo", mode=EFFORT)
        expected["effort"] = [1.2, .7]
    if named:
        fields["name"] = "cmd.id"
        expected["id"] = ["B", "A"]
    doc["io"]["joint_command"]["fields"] = fields
    profile = _validate_profile(doc)
    assert profile.controller_modes == (frame.mode,)
    assert set(describe(profile)["command_fields"]) == set(columns)
    args = dict(joint_state=STATE, stamp=STAMP, sequence=1)
    encoder = commands.CommandEncoder(profile)
    encoder.prepare(frame.target_id, frame.mode)
    assert encoder(frame, **args) == {"cmd": expected}


def test_fixed_order_position_only_live_preflight_and_frame_type():
    doc = _profile().document
    del doc["limits"]["gains"]
    io = doc["io"]
    spec = io.pop("joint_command")
    del spec["units"]
    spec.update(type="sensor_msgs/msg/JointState", fields={"position": "position"})
    io["outputs"] = {"motors": spec}
    profile = require_output(_validate_profile(doc), "demo")
    assert "limits.gains" not in profile.pending
    assert _encode(profile) == {"outputs.motors": {"position": [.2, -.25]}}
    with pytest.raises(AdapterError, match="unsupported"):
        _encode(profile, control(target_id="demo", mode=EFFORT))
    spec["fields"] = {"effort": "effort"}
    with pytest.raises(AdapterError, match="unsupported"):
        _encode(_validate_profile(doc))


def test_split_columns_and_gain_limits_by_joint(doc):
    io = doc["io"]
    base = io.pop("joint_command")
    io["outputs"] = {
        "angles": dict(base, fields={"position": "position"}),
        "left": dict(base, topic="/left", joint="joint0", fields={"kp": "P", "effort": "torque"}),
        "right": dict(base, topic="/right", joint="joint1", fields={"kd": "D", "effort": "torque"},
                      effort_mode="zero"),
    }
    gains = doc["limits"]["gains"] = dict(kp={"joint0": [0, 15]}, kd={"joint1": [0, 1]})
    profile = _validate_profile(doc)
    assert _encode(profile) == {
        "outputs.angles": {"position": [.2, -.25]},
        "outputs.left": {"P": 10., "torque": -.2},
        "outputs.right": {"D": .8, "torque": 0.},
    }
    preview = shadow(FRAME, profile, 0, .01)["targets"]
    assert preview["joint1"]["effort"] == 0 and preview["joint0"]["effort"] == -.2
    state = SimpleNamespace(target_id="demo", generation=1,
                            joints=[SimpleNamespace(name=k) for k, _ in FRAME.targets])
    output_gate(profile, state)
    del gains["kp"]
    gate = output_gate(_validate_profile(doc), state)
    assert gate.joints["joint0"].kp is None
    assert gate.joints["joint1"].kd.high == 1
    gains["kp"] = {"joint1": [0, 10]}
    with pytest.raises(AdapterError, match="limits.gains.kp.joint0"):
        output_gate(_validate_profile(doc), state)
    io["outputs"]["left"]["fields"]["position"] = "q"
    with pytest.raises(ManifestError, match="duplicate joint"):
        _validate_profile(doc)


def test_nested_item_subset_and_no_gains(doc):
    spec = doc["io"]["joint_command"]
    spec["fields"] = {"items": "data.targets", "velocity": "speed.value"}
    del doc["limits"]["gains"]
    profile = _validate_profile(doc)
    assert _encode(profile) == {"data": {"targets": [{"speed": {"value": .5}}] * 2}}
    with pytest.raises(AdapterError, match="position"):
        calibration_gains(profile)


@pytest.mark.parametrize("fields", [{"name": "ids"}, {"stamp": "time"}, {"not_a_source": "q"},
                                    {"position": "x", "kp": "x.y"}])
def test_unusable_output_fields_fail_before_ros(doc, fields):
    io = doc["io"]
    io["outputs"] = {"arm": dict(io.pop("joint_command"), fields=fields)}
    with pytest.raises(ManifestError, match="field"):
        _validate_profile(doc)


def test_damping_requires_every_joint_to_receive_all_pd_fields(doc):
    io = doc["io"]
    doc["lifecycle"]["on_stop"] = [dict(action="damping", kd=.2, duration_s=.5)]
    base = io.pop("joint_command")
    io["outputs"] = {
        "positions": dict(base, fields={"position": "q"}),
        "rest": dict(base, topic="/rest", joint="joint0",
                     fields=dict(velocity="dq", kp="p", kd="d", effort="tau")),
    }
    with pytest.raises(ManifestError, match="damping requires"):
        _validate_profile(doc)
    del io["outputs"]["rest"]["joint"]
    assert _validate_profile(doc).controller_modes == (POSITION_PD,)
