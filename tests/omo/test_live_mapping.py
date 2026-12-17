"""Per-input mapping reuse on a fictional ROS graph with independent callbacks."""

from copy import deepcopy

import pytest

from botlab._compat import zip
from omo._errors import AdapterError
from omo.real.ros_port import RosPort
from omo.real.samples import LiveMapping, LiveSample, map_recording
from omo.real.sender import latest_sample
from tests.omo.test_ros_port import _arm, _profile
from tests.omo.test_ros_port import ros as ros


@pytest.fixture
def paused(ros):
    with RosPort(_profile(), "demo", output=True) as port:
        sender = _arm(port)
        ros.pause = True
        ros.emit()
        yield port, sender


def test_one_mapping_per_source_update(paused, ros):
    port, sender = paused

    def read():
        _, recording, stamp = port.sample()
        return sender.read_sample(recording, stamp)[0]

    initial = read()
    held = read()
    assert held.joints is initial.joints and held.imu is initial.imu
    # A fresh callback can use the same values and ROS stamp.
    ros.callbacks["/bench/joints"](port._latest["joint_state"][2])
    joints = read()
    assert joints.joints == held.joints and joints.joints is not held.joints
    assert joints.imu is held.imu
    ros.callbacks["/bench/imu"](port._latest["imu"][2])
    imu = read()
    assert imu.joints is joints.joints and imu.imu is not joints.imu


def test_repeated_snapshot_still_checks_device_and_ages(paused):
    port, sender = paused
    _, recording, stamp = port.sample()
    initial = sender.read_sample(recording, stamp)
    sec, ns = divmod(stamp["nanosec"] + 1_000_000, 10**9)
    later = sender.read_sample(recording, {"sec": stamp["sec"] + sec, "nanosec": ns})
    assert later[-1] - initial[-1] == pytest.approx(.001, abs=1e-6)
    with pytest.raises(AdapterError, match="stale measurement"):
        sender.read_sample(recording, dict(stamp, sec=stamp["sec"] + 1))
    with pytest.raises(AdapterError, match="device_id or model"):
        sender.read_sample(dict(recording, device_id="another"), stamp)
    with pytest.raises(AdapterError, match="calibration version"):
        sender.read_sample(dict(recording, calibration_version="bad"), stamp)


@pytest.mark.parametrize("role", ["joint_state", "imu"])
def test_mutating_raw_input_cannot_reuse_previous_conversion(paused, role):
    port, sender = paused
    _, recording, stamp = port.sample()
    source = recording["samples"][0][role]
    values = source["effort"] if role == "joint_state" else source["angular_velocity"]
    key = 0 if isinstance(values, list) else "x"
    values[key] = 0.
    previous = sender.read_sample(recording, stamp)[0]
    values[key] = False  # compares equal to zero, but not a measurement
    with pytest.raises(AdapterError, match="finite number"):
        sender.read_sample(recording, stamp)
    values[key] = .05
    current = sender.read_sample(recording, stamp)[0]
    assert current != previous


def test_reuse_does_not_hide_invalid_imu_or_refresh_after_remapping(paused):
    port, sender = paused
    _, recording, stamp = port.sample()
    original = sender.read_sample(recording, stamp)[0]
    sample = recording["samples"][0]
    detached = dict(recording, samples=[deepcopy(dict(sample))])
    mapped = latest_sample(port.manifest, "demo", detached, stamp)[0]
    assert original == mapped and original.joints is not mapped.joints
    sample["imu"]["orientation_covariance"][0] = -1
    with pytest.raises(AdapterError, match="unavailable"):
        sender.read_sample(recording, stamp)


@pytest.mark.parametrize("nested", [False, True])
def test_joint_rows_preserve_order_and_reject_mutation_in_the_same_generation(paused, nested):
    port, _ = paused
    _, recording, _ = port.sample()
    expected = map_recording(port.manifest, "demo", recording)[0]
    profile = deepcopy(port.manifest)
    spec = profile.document["io"]["joint_state"]
    spec["fields"].update(items="rows", position="motor.q" if nested else "position")
    data = deepcopy(dict(recording["samples"][0]))
    joint = data["joint_state"]
    rows = [dict(name=name, velocity=dq, effort=tau, **({"motor": {"q": q}} if nested else {"position": q}))
            for name, q, dq, tau in zip(*(joint[k] for k in ("name", "position", "velocity", "effort")), strict=True)]
    joint["rows"] = rows
    recording["samples"] = [LiveSample(data, port._latest, LiveMapping(profile))]
    first = map_recording(profile, "demo", recording)[0]
    assert first == expected and map_recording(profile, "demo", recording)[0].joints is first.joints
    rows.reverse()
    assert map_recording(profile, "demo", recording)[0] == expected
    rows[0]["name"] = rows[1]["name"]
    with pytest.raises(AdapterError, match="duplicate vendor"):
        map_recording(profile, "demo", recording)


def test_native_observation_matches_recording_without_rechecking_layout(paused, monkeypatch):
    port, sender = paused
    _, recording, stamp = port.sample()
    expected = sender.read_sample(recording, stamp)
    sample = recording["samples"][0]
    monkeypatch.setattr("omo.real.samples._layout", lambda *_: pytest.fail("unexpected layout check"))
    measured = sample.cache.measured(sample, stamp, 0.)
    assert measured == expected
