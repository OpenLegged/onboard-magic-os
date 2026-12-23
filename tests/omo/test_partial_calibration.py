"""Joint and IMU calibration in the in-memory two-joint ROS bench."""

import json
from copy import deepcopy
from unittest.mock import Mock

import pytest

from omo._errors import AdapterError
from omo.adapter.manifest import _validate_profile
from omo.real import live
from omo.real.commands import encode_command
from omo.real.ros_port import RosPort, require_output
from tests.omo.conftest import control, pd, remove_field, set_field
from tests.omo.test_mapped_inputs import _doc as mapped_document
from tests.omo.test_ros_port import _profile
from tests.omo.test_ros_port import ros as ros


def _document():
    doc = _profile().document
    doc["lifecycle"] = {"on_start": [], "on_stop": []}
    doc["behaviors"]["hold"] = {
        "mode": "position_pd", "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": .5, "joint1": .8},
    }
    doc["calibration"]["joints"]["joint1"]["zero_rad"] = .15
    return doc


@pytest.mark.parametrize("omit", [False, True], ids=["null", "omitted"])
@pytest.mark.parametrize("missing, coordinates, positions, sign_b", [
    ("calibration.imu", "calibrated", (.1, .45), -1),
    ("calibration.joints.joint0", "partial", (.2, .45), -1),
    ("calibration.joints.joint1", "partial", (.1, -.3), 1),
    ("calibration.joints.joint1.zero_rad", "partial", (.1, .3), -1),
    ("calibration.joints.joint1.direction", "partial", (.1, -.45), 1),
    ("calibration.joints", "sensor", (.2, -.3), 1),
    ("calibration", "sensor", (.2, -.3), 1),
])
def test_independent_joint_coordinates_and_inverse_commands(ros, missing, omit, coordinates, positions, sign_b):
    doc = _document()
    if omit:
        remove_field(doc, missing)
    else:
        set_field(doc, missing, None)
    original = deepcopy(doc)
    profile = _validate_profile(doc)
    stored = deepcopy(profile.document["calibration"])
    # The wire order B, A is the reverse of the project's joint0, joint1.
    raw = ros.pair["joint_state"]
    raw.update(velocity=[-.4, .3], effort=[1.1, .2])
    with RosPort(profile, "demo") as port:
        reading = port.read()
    assert reading.calibrated is False
    assert reading.joint_coordinates == coordinates
    joints = reading.state.joints
    assert [j.position for j in joints] == pytest.approx(positions)
    assert [j.velocity for j in joints] == pytest.approx([.3, sign_b * -.4])
    assert [j.effort for j in joints] == pytest.approx([.2, sign_b * 1.1])

    with pytest.raises(AdapterError, match="calibration"):
        require_output(profile, "demo")
    effective = require_output(profile, "demo", calibration=True)
    targets = [(j.name, pd(j.position + .02, dq_des=j.velocity, tau_ff=j.effort)) for j in joints]
    command = encode_command(effective, control(target_id="demo", targets=targets),
                             joint_state=raw, stamp=raw["header"]["stamp"], sequence=1)
    assert command["name"] == ["B", "A"]
    assert command["position"] == pytest.approx([-.3 + sign_b * .02, .22])
    assert command["velocity"] == pytest.approx(raw["velocity"])
    assert command["effort"] == pytest.approx(raw["effort"])
    assert doc == original and profile.document["calibration"] == stored


@pytest.mark.parametrize("fields, orientation, angular, linear", [
    ({"sensor_to_body_wxyz": [0, 1, 0, 0]}, (0, -1, 0, 0), (1, -2, -3), (4, -5, -6)),
    ({"gyro_bias_rad_s": [.25, .5, 1]}, (1, 0, 0, 0), (.75, 1.5, 2), (4, 5, 6)),
    ({"accel_bias_m_s2": [.5, 1, 2]}, (1, 0, 0, 0), (1, 2, 3), (3.5, 4, 4)),
    ({"sensor_to_body_wxyz": [0, 1, 0, 0], "gyro_bias_rad_s": [.25, .5, 1]},
     (0, -1, 0, 0), (.75, -1.5, -2), (4, -5, -6)),
    # Individual bias axes are usable even when the mounting quaternion is incomplete.
    ({"sensor_to_body_wxyz": [None, 1, 0, 0], "gyro_bias_rad_s": [None, .5, None],
      "accel_bias_m_s2": [.5, None, 2]}, (1, 0, 0, 0), (1, 1.5, 3), (3.5, 5, 4)),
])
def test_imu_applies_each_available_correction_independently(ros, fields, orientation, angular, linear):
    doc = _document()
    imu = doc["calibration"]["imu"]
    doc["calibration"]["imu"] = {key: fields.get(key) for key in imu}
    profile = _validate_profile(doc)
    ros.pair["imu"].update(angular_velocity=[1, 2, 3], linear_acceleration=[4, 5, 6])
    with RosPort(profile, "demo") as port:
        reading = port.read()
    assert not reading.calibrated and reading.joint_coordinates == "calibrated"
    assert [j.position for j in reading.state.joints] == pytest.approx([.1, .45])
    assert reading.state.imu.orientation == pytest.approx(orientation)
    assert reading.state.imu.angular_velocity == pytest.approx(angular)
    assert reading.state.imu.linear_acceleration == pytest.approx(linear)
    with pytest.raises(AdapterError, match="calibration"):
        require_output(profile, "demo")


@pytest.mark.parametrize("partial", [False, True])
def test_foreign_device_uses_no_joint_or_imu_correction(ros, partial):
    doc = _document()
    doc["calibration"]["imu"].update(sensor_to_body_wxyz=[0, 1, 0, 0], gyro_bias_rad_s=[1, 2, 3])
    if partial:
        doc["calibration"]["imu"]["accel_bias_m_s2"] = None
    profile = _validate_profile(doc)
    with RosPort(profile, "another-device") as port:
        reading = port.read()
    assert not reading.calibrated and reading.joint_coordinates == "sensor"
    assert [j.position for j in reading.state.joints] == pytest.approx([.2, -.3])
    assert reading.state.imu.orientation == (1, 0, 0, 0)
    assert reading.state.imu.angular_velocity == (0, 0, 0)
    with pytest.raises(AdapterError, match="device"):
        require_output(profile, "another-device", calibration=True)
    assert not ros.calls


def test_policy_without_an_imu_still_requires_its_joint_calibration():
    doc = mapped_document()
    assert require_output(_validate_profile(doc), "demo").input_roles == ("joint_state",)
    doc["calibration"]["joints"]["joint1"]["direction"] = None
    with pytest.raises(AdapterError, match="calibration"):
        require_output(_validate_profile(doc), "demo")


@pytest.mark.parametrize("missing, coordinates", [
    ("calibration.imu.sensor_to_body_wxyz", "calibrated"),
    ("calibration.joints.joint0.zero_rad", "partial"),
])
def test_sine_starts_at_measured_position_and_moves_in_corrected_direction(
    ros, tmp_path, monkeypatch, capsys, missing, coordinates,
):
    monkeypatch.setenv("HOME", str(tmp_path))
    doc = _document()
    set_field(doc, missing, None)
    settings = dict(joint="joint1", amplitude=.01, frequency=1, duration=.08)
    live._drive(tmp_path, _validate_profile(doc), "demo",
                dict(confirm_motion=True, generation=1, calibration=settings), Mock(return_value=True))
    packets = [json.loads(line[10:]) for line in capsys.readouterr().out.splitlines()
               if line.startswith("omo-live: ")]
    first = packets[0]
    assert first["calibrated"] is False and first["joint_coordinates"] == coordinates
    assert first["joints"]["joint1"]["position"] == pytest.approx(.45)
    assert first["command"]["targets"]["joint1"]["position"] == pytest.approx(.45)
    frames = [item for item in ros.calls if isinstance(item, dict)]
    assert frames[0]["name"] == ["B", "A"]
    assert frames[0]["position"] == pytest.approx([-.3, .2])
    assert all(item["position"][1] == pytest.approx(.2) for item in frames)
    assert frames[-1]["position"][0] < -.3
