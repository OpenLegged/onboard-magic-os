"""One physical feedback subscription can feed the joints and built-in IMU."""
import json
from types import SimpleNamespace

import pytest

from omo import _clock as time
from omo._errors import AdapterError, ManifestError
from omo.adapter import MANIFEST_PATH, validate_manifest
from omo.adapter.manifest import _validate_profile, read_yaml
from omo.adapter.routes import expand_groups
from omo.real import describe, inspect_graph, reader
from omo.real.mapped_inputs import InputMap, input_endpoints
from omo.real.ros_port import RosPort
from omo.real.samples import map_recording
from tests.omo.conftest import EXAMPLE
from tests.omo.test_real_graph import peer
from tests.omo.test_ros_port import _arm, _profile
from tests.omo.test_ros_port import ros as ros

TOPIC = "/bench/joints"
KIND = "example_msgs/msg/LowState"


@pytest.mark.parametrize("identity", [{"node": "/bench/driver"}, {"source": "bare_dds"}])
def test_grouped_imu_inherits_the_declared_publisher(identity):
    endpoint = dict(identity, topic=TOPIC, type=KIND, qos={"depth": 2})
    fields = dict(stamp="header.stamp", joints={"items": "motors", "position": "q"},
                  imu={"orientation": "base.quaternion", "angular_velocity": "base.gyro",
                       "linear_acceleration": "base.acc"})
    doc = {"io": {"inputs": {"lowstate": dict(endpoint, fields=fields)}, "clocks": {"lowstate": "ros"}}}
    expand_groups(doc)
    joint, imu = doc["io"]["inputs"].values()
    for binding in (joint, imu):
        assert {k: v for k, v in binding.items() if k not in ("fields", "role")} == endpoint
        assert binding["fields"]["stamp"] == "header.stamp"
    assert imu["role"] == "imu"
    assert doc["io"]["clocks"] == {"lowstate": "ros", "lowstate_imu": "ros"}


@pytest.mark.parametrize("receipt", [True, False])
def test_public_lowstate_single_packet_preserves_joint_selection_and_imu_calibration(receipt):
    path = EXAMPLE / MANIFEST_PATH
    doc = read_yaml(path)
    io = doc["io"]
    io["inputs"] = {"lowstate": dict(
        node="/bench/driver", topic=TOPIC, type=KIND,
        fields=dict(
            stamp="header.stamp", joints=dict(items="motors", position="q", velocity="dq", effort="tau"),
            imu=dict(orientation="base.quaternion", angular_velocity="base.gyro", linear_acceleration="base.acc"),
        ),
    )}
    if receipt:
        io.pop("clocks")
    else:
        io["clocks"] = {"lowstate": "ros"}
    io["vendor_map"] = {"joint0": {"input": "lowstate.joints[3]"}, "joint1": {"input": "lowstate.joints[1]"}}
    doc["calibration"]["imu"]["gyro_bias_rad_s"] = [1., 0., 0.]
    profile = validate_manifest(doc, path=path)
    assert profile.ready and profile.input_roles == ("joint_state", "imu")
    report = describe(profile)
    mapping = InputMap(report["endpoints"], report["vendor_map"])
    assert list(mapping.sources) == ["inputs.lowstate"]
    packet = dict(
        header=dict(stamp=dict(sec=10, nanosec=2)),
        motors=[dict(q=q, dq=0, tau=0) for q in (2., -.3, 3., .2)],
        base=dict(quaternion=[1., 0., 0., 0.], gyro=[1.5, 2., 3.], acc=[0., 0., 9.81]),
    )
    sample, _, _ = mapping.snapshot({"inputs.lowstate": packet}, {"inputs.lowstate": 10.1}, receipt=receipt)
    assert sample["received_by_role_s"] == dict(joint_state=10.1, imu=10.1)
    report.update(device_id="demo", samples=[sample])
    state, = map_recording(profile, "demo", report)
    assert [j.position for j in state.joints] == pytest.approx([.1, .3])
    assert state.imu.angular_velocity == (.5, 2., 3.)
    assert state.imu.orientation == (1., 0., 0., 0.)
    assert state.imu.linear_acceleration == (0., 0., 9.81)


def _document(*, receipt=False):
    doc = _profile().document
    io = doc["io"]
    joints = io.pop("joint_state")
    joints.update(type=KIND, joints=["joint0", "joint1"], qos=io["qos"]["joint_state"])
    imu = io.pop("imu")
    imu.update(role="imu", type=KIND, topic=TOPIC, qos=io["qos"]["imu"])
    for key in ("orientation", "angular_velocity", "linear_acceleration"):
        imu["fields"][key] = "inertial." + key
    io["inputs"] = {"lowstate": joints, "motion": imu}
    if receipt:
        io["clocks"] = None
        for spec in io["inputs"].values():
            spec["fields"]["publish_stamp"] = "header.stamp"
    return doc


def _bench(ros, *, receipt=False):
    ros.publishers[TOPIC] = [peer("driver", KIND)]
    subscribe = ros.create_subscription

    def once(kind, topic, callback, qos):
        assert topic == TOPIC and topic not in ros.callbacks
        return subscribe(kind, topic, callback, qos)

    ros.create_subscription = once
    ros.emit = lambda: ros.callbacks[TOPIC]({
        **ros.pair["joint_state"], "header": {"stamp": time.monotonic()},
        "healthy": True, "manual": ros.manual, "is_stopped": ros.acknowledge,
        "inertial": ros.pair["imu"],
    })
    return _validate_profile(_document(receipt=receipt))


@pytest.mark.parametrize("receipt", [True, False])
def test_inspect_and_replay_validate_shared_imu_source(ros, receipt):
    profile = _bench(ros, receipt=receipt)
    report = describe(profile)
    report.update(action="inspect", device_id="demo")
    inspect_graph(ros, report)
    reader._sample(ros, SimpleNamespace(spin_once=lambda *a, **kw: ros.emit()), report, 3, 1.)
    assert not report["differences"]
    assert len(report["quality"]["sources"]) == 1
    assert report["quality"]["imu"]["complete"]
    recording = json.loads(json.dumps(report))
    states = map_recording(profile, "demo", recording)
    assert len(states) == 3 and states[0].imu.orientation == (1, 0, 0, 0)
    assert [j.position for j in states[0].joints] == pytest.approx([.1, .3])
    recording["samples"][0]["imu"]["inertial"]["angular_velocity"]["z"] = 1.
    with pytest.raises(AdapterError, match="shared IMU snapshot"):
        map_recording(profile, "demo", recording)


@pytest.mark.parametrize("receipt", [True, False])
def test_shared_imu_supervision_uses_one_subscription_and_age(ros, receipt):
    profile = _bench(ros, receipt=receipt)
    with RosPort(profile, "demo", output=True) as port:
        _arm(port)
        health, recording, _ = port.sample()
        assert len(health.topic_receipts) == len(port.input_times.topics) == 1
        assert health.topic_receipts[0][0] == TOPIC
        sample = recording["samples"][0]
        assert sample["imu"] is sample["sources"]["inputs.lowstate"]
        assert sample.imu_sequence == sample.joint_sequence
        state, = map_recording(port.manifest, "demo", recording)
        assert state.imu.orientation == (1, 0, 0, 0)
        assert [j.position for j in state.joints] == pytest.approx([.1, .3])


def test_monitor_shared_imu_and_calibration_only_feedback(ros):
    profile = _bench(ros)
    with RosPort(profile, "demo") as port:
        assert port.read().state.imu is not None
        assert len(port.input_times.topics) == 1
        assert port._joint_map.imu_source is None
    assert not ros.calls
    for report in (describe(profile, joints_only=True), describe(profile.for_live("demo", calibration=True))):
        endpoint, = [ep for ep in report["endpoints"] if ep["direction"] == "read"]
        assert "shared_imu" not in endpoint


@pytest.mark.parametrize("inspect", [False, True])
def test_shared_imu_unavailable_covariance_is_checked_on_nested_message(ros, inspect):
    profile = _bench(ros)
    ros.pair["imu"]["orientation_covariance"] = [-1]
    if inspect:
        report = describe(profile)
        inspect_graph(ros, report)
        reader._sample(ros, SimpleNamespace(spin_once=lambda *a, **kw: ros.emit()), report, 1, 1.)
        assert not report["quality"]["imu"]["complete"]
        assert any("unavailable" in issue for issue in report["differences"])
        return
    with RosPort(profile, "demo") as port:
        reading = port.read()
        assert reading.state.imu is None
        assert any("orientation is unavailable" in w for w in reading.warnings)


def test_duplicate_publication_cannot_refresh_or_replace_shared_imu(ros):
    with RosPort(_bench(ros, receipt=True), "demo", output=True) as port:
        _arm(port)
        ros.pause = True
        health, recording, _ = port.sample()
        first = recording["samples"][0]
        packet = first["sources"]["inputs.lowstate"]
        ros.callbacks[TOPIC]({**packet, "inertial": {}})
        repeated, recording, _ = port.sample()
        assert repeated.topic_receipts == health.topic_receipts
        second = recording["samples"][0]
        assert second["imu"] == first["imu"]
        assert second.imu_sequence == first.imu_sequence


@pytest.mark.parametrize(("field", "value"), [
    ("type", "sensor_msgs/msg/Imu"), ("node", "/another_node"), ("qos", {"depth": 9}),
])
def test_imu_on_same_topic_requires_identical_publisher(field, value):
    doc = _document()
    doc["io"]["inputs"]["motion"][field] = value
    with pytest.raises(ManifestError, match="conflicting shared topic"):
        _validate_profile(doc)


def test_shared_imu_cannot_add_a_second_source_to_a_named_input():
    io = _validate_profile(_document()).document["io"]
    io["imu"]["source"] = "bare_dds"
    with pytest.raises(ManifestError, match="conflicting shared topic"):
        input_endpoints(io)
