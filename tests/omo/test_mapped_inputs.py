"""Project-to-wire mappings, using local in-memory ROS data only."""

import copy
import json
import math
import shutil
from types import SimpleNamespace

import pytest

from omo import _clock as time
from omo._errors import AdapterError, AuthorityError, ManifestError
from omo.adapter import load_manifest
from omo.adapter.manifest import _validate_profile
from omo.real import describe, inspect_graph, reader
from omo.real.live import packet
from omo.real.mapped_inputs import InputMap, input_endpoints, normalize_inputs
from omo.real.proposals import compute_proposals
from omo.real.ros_port import RosPort
from omo.real.samples import map_recording
from tests.omo.conftest import EXAMPLE, ROOT, control, profile_path
from tests.omo.test_authority import Clock
from tests.omo.test_real_graph import peer
from tests.omo.test_ros_port import _arm, _profile
from tests.omo.test_ros_port import ros as ros

MOTOR = "example_msgs/msg/MotorState"
BASE = {"type": MOTOR, "node": "/bench/driver"}
SI = dict(position="rad", velocity="rad/s", effort="Nm")
COLUMNS = dict(position="q", velocity="dq", effort="tau")
FLAGS = dict(device_ok="ok", manual_takeover="manual", stopped="stopped")


def _motor(topic, **spec):
    return dict(BASE, topic=topic, fields=dict(COLUMNS, stamp="t", **FLAGS), units=SI.copy(), **spec)


def _packet(q, t=10., **flags):
    return dict(dict(q=q, dq=q * 2, tau=-q, t=t, ok=True, manual=False, stopped=False), **flags)


def _sensor(topic):
    return dict(BASE, sensor="pressure", size=1, topic=topic, field="kpa", fields={"stamp": "t"})


def _doc():
    doc = _profile().document
    io = doc["io"]
    io.pop("joint_state")
    io.pop("imu")
    doc["calibration"].pop("imu")
    doc["capabilities"]["sensors"] = ["q1", "q2"]
    io["clocks"] = {"joint_state": "ros"}
    io["inputs"] = {f"q{i+1}": _motor(f"/q{i+1}", joint=f"joint{i}") for i in (0, 1)}
    return doc


def _mapping(doc):
    report = describe(_validate_profile(doc))
    return InputMap(report["endpoints"], report["vendor_map"])


def _snapshot(mapping, messages):
    return mapping.snapshot(messages, dict.fromkeys(messages, 10.01), receipt=False)


def test_22_scalar_feedback_topics_follow_project_order_and_require_all_channels():
    names = [f"q{i+1}" for i in range(22)]
    inputs = {n: _motor(f"/{n}") for n in reversed(names)}
    doc = {"joints": {"canonical_order": names}, "io": {"inputs": inputs}, "capabilities": {}}
    normalize_inputs(doc)
    endpoints = input_endpoints(doc["io"])
    assert len(endpoints) == 22
    mapping = InputMap([dict(ep, role=k, direction="read") for k, ep in endpoints.items()],
                       doc["joints"]["vendor_map"])
    packets = {f"inputs.{n}": _packet(i, manual=i == 2, stopped=i != 6, ok=i != 18)
               for i, n in enumerate(names)}
    joint = _snapshot(mapping, packets)[0]["joint_state"]
    assert joint["name"] == names
    assert joint["position"] == list(range(22))
    assert joint["manual_takeover"] and not joint["device_ok"] and not joint["stopped"]
    packets["inputs.q7"]["t"] -= .03
    joint = _snapshot(mapping, packets)[0]["joint_state"]
    assert joint["latest_stamp"] - joint["stamp"] == pytest.approx(.03)
    del packets["inputs.q7"]
    with pytest.raises(AdapterError, match="missing"):
        _snapshot(mapping, packets)


def test_unset_legacy_stopped_bit_is_optional_on_each_topic():
    doc = _doc()
    doc["io"]["inputs"]["q1"]["fields"]["stopped"] = None
    manifest = _validate_profile(doc).for_live("demo")
    assert not manifest.output_pending
    inputs = manifest.document["io"]["inputs"]
    assert "stopped" not in inputs["q1"]["fields"]
    assert inputs["q2"]["fields"]["stopped"] == FLAGS["stopped"]


def test_split_columns_grouped_arrays_and_shared_sensor_are_subscribed_once():
    doc = _doc()
    doc["capabilities"]["sensors"] = ["pressure", "a", "b"]
    doc["io"]["inputs"] = {
        "p": _sensor("/positions"),
        "a": dict(BASE, topic="/positions", joints=["joint1", "joint0"],
                  fields=dict(stamp="t", position="meas.q"), units=dict(position="deg")),
        "b": dict(BASE, topic="/rest", fields=dict(stamp="t", items="motors", name="id", velocity="d", effort="e"),
                  units=dict(velocity="deg/s", effort="Nm")),
    }
    doc["joints"]["vendor_map"] = {"joint1": "B", "joint0": "A"}
    mapping = _mapping(doc)
    assert set(mapping.sources) == {"inputs.p", "inputs.b"}
    only = describe(_validate_profile(doc), joints_only=True)
    assert [ep["role"] for ep in only["endpoints"] if ep["direction"] == "read"] == ["inputs.p", "inputs.b"]
    messages = {"inputs.p": dict(t=10., kpa=15., meas={"q": [180, 90]}),
                "inputs.b": dict(t=10., motors=[dict(id="B", d=-180, e=-2), dict(id="A", d=90, e=5)])}
    result, measurements, _ = _snapshot(mapping, messages)
    joint = result["joint_state"]
    assert joint["position"] == pytest.approx([math.pi / 2, math.pi])
    assert joint["velocity"] == pytest.approx([math.pi / 2, -math.pi])
    assert joint["effort"] == [5, -2]
    assert measurements == {"pressure": (15.,)}
    messages["inputs.b"]["motors"][1]["id"] = "B"
    with pytest.raises(AdapterError, match="vendor"):
        _snapshot(mapping, messages)


def test_named_sensor_combines_scalar_paths_and_array_elements_in_project_order():
    doc = _doc()
    doc["io"]["inputs"]["pad"] = dict(_sensor("/q1"), sensor="wrist", size=3,
                                       field=["vector.z", "q", {"field": "values", "index": 1}])
    mapping = _mapping(doc)
    messages = {"inputs.q1": dict(_packet(.2), vector={"z": 7.}, values=[1., 3.]),
                "inputs.q2": _packet(.5)}
    assert _snapshot(mapping, messages)[1] == {"wrist": (7., .2, 3.)}
    messages["inputs.q1"]["values"][1] = math.inf
    with pytest.raises(AdapterError):
        _snapshot(mapping, messages)
    messages["inputs.q1"]["values"].pop()
    with pytest.raises(AdapterError, match="out of range"):
        _snapshot(mapping, messages)


@pytest.mark.parametrize("fields", [[], ["q"], ["q", "bad."], ["q", {"field": "v", "index": -1}],
                                    ["q", {"field": "v", "index": True}]])
def test_sensor_components_require_exact_size_and_valid_paths(fields):
    doc = _doc()
    doc["io"]["inputs"]["pad"] = dict(_sensor("/q1"), size=2, field=fields)
    with pytest.raises(ManifestError, match="sensor component"):
        _validate_profile(doc)


def _split_sensor():
    doc = _doc()
    doc["io"]["inputs"].update(
        left=dict(_sensor("/q1"), sensor="load", size=3, field=["q", "tau"], indices=[2, 0]),
        right=dict(_sensor("/q2"), sensor="load", size=3, field="dq", indices=[1]),
    )
    return doc


def test_sensor_components_from_two_topics_share_one_project_vector():
    from omo.real.worker import _layout

    doc = _split_sensor()
    messages = {"inputs.q1": _packet(1.), "inputs.q2": _packet(2.)}
    assert _snapshot(_mapping(doc), messages)[1] == {"load": (-1., 4., 1.)}
    assert _layout(_validate_profile(doc))["measurements"] == [["load", 3]]


@pytest.mark.parametrize("change,issue", [
    ({"indices": [2]}, "duplicate"),
    ({"indices": [True]}, "invalid sensor indices"),
    ({"indices": [3]}, "invalid sensor indices"),
    ({"size": 4}, "inconsistent sensor size"),
    ({"indices": [1, 1]}, "duplicate"),
    (None, "missing sensor components"),
])
def test_split_sensor_declares_each_project_component_exactly_once(change, issue):
    doc = _split_sensor()
    inputs = doc["io"]["inputs"]
    if change is None:
        del inputs["right"]
    else:
        inputs["right"].update(change)
    with pytest.raises(ManifestError, match=issue):
        _validate_profile(doc)


def test_scalar_aliases_can_index_one_packet_and_bind_different_fields():
    doc = _doc()
    for i, spec in enumerate(doc["io"]["inputs"].values()):
        spec.update(index=1-i, topic="/motors")
    mapping = _mapping(doc)
    msg = _packet(0)
    msg.update(q=[.2, .1], dq=[2, 1], tau=[1, 2])
    assert _snapshot(mapping, {"inputs.q1": msg})[0]["joint_state"]["position"] == [.1, .2]
    msg["q"].pop()
    with pytest.raises(AdapterError, match="out of range"):
        _snapshot(mapping, {"inputs.q1": msg})


@pytest.mark.parametrize("change,issue", [
    (dict(fields=dict(COLUMNS, stamp="t", device_ok="ok", stopped="ok")), "conflicting status"),
    (dict(joint="joint0"), "duplicate"),
    (dict(joint="unknown"), "invalid"),
    (dict(units=dict(SI, position="m")), "unsupported unit"),
    (dict(topic="bad"), "absolute"),
    (dict(topic="/q1", type="other_msgs/msg/Motor"), "conflicting"),
    (dict(fields=dict(COLUMNS, stamp="t.")), "field path"),
    (dict(qos={"depth": 0}), "reliability"),
    (dict(fields=dict(stamp="t", velocity="dq"), units=dict(velocity="rad/s")), "missing project"),
])
def test_invalid_bindings_fail_before_ros_discovery(change, issue):
    doc = _doc()
    doc["io"]["inputs"]["q2"].update(change)
    with pytest.raises(ManifestError, match=issue):
        _validate_profile(doc)


def test_standard_jointstate_shorthand_and_legacy_input_plus_named_sensor():
    doc = _profile().document
    io = doc["io"]
    io["inputs"] = {"p": _sensor("/pressure")}
    assert set(_mapping(doc).sources) == {"inputs.p", "inputs.joint_state"}
    joint = io.pop("joint_state")
    io["inputs"]["all"] = {k: joint[k] for k in ("topic", "node", "type")}
    result = _snapshot(_mapping(doc), {"inputs.p": dict(t=10., kpa=7.), "inputs.all": {
        "header": {"stamp": 10.}, "name": ["B", "A"], "position": [2., 1.],
        "velocity": [1., 2.], "effort": [0., 0.],
    }})
    assert result[0]["joint_state"]["position"] == [1., 2.]


def test_alias_imu_uses_its_declared_clock_and_qos():
    doc = _doc()
    io = doc["io"]
    template = _profile().document
    io["inputs"]["base"] = dict(template["io"]["imu"], role="imu")
    io["clocks"]["base"] = "ros"
    io["qos"]["base"] = io["qos"].pop("imu")
    doc["capabilities"]["sensors"].append("base")
    doc["calibration"]["imu"] = template["calibration"]["imu"]
    profile = _validate_profile(doc)
    assert profile.input_roles == ("joint_state", "imu")
    assert profile.document["io"]["clocks"]["imu"] == "ros"
    assert not describe(profile)["differences"]


def _bench(ros, *, split_outputs=False, receipt=False, echo=False):
    doc = _doc()
    io = doc["io"]
    if echo:
        for spec in io["inputs"].values():
            spec["fields"]["meas_stamp"] = "measured"
    io["inputs"]["pressure"] = _sensor("/q1")
    if receipt:
        io["clocks"] = None
        for spec in io["inputs"].values():
            spec["fields"].pop("stamp")
    if split_outputs:
        command = io.pop("joint_command")
        io["outputs"] = {}
        for i in (0, 1):
            topic = f"/target{i}"
            io["outputs"][f"m{i}"] = dict(copy.deepcopy(command), joint=f"joint{i}", topic=topic)
            ros.publishers[topic] = []
    for topic in ("/q1", "/q2"):
        ros.publishers[topic] = [peer("driver", MOTOR)]
    ros.get_subscriptions_info_by_topic = lambda name: ros.subscribers
    ros.create_subscription = lambda msg, name, callback, qos: ros.callbacks.__setitem__(name, callback)

    def emit():
        stamp = time.monotonic()
        for name, value in (("/q2", -.3), ("/q1", .2)):
            ros.callbacks[name](_packet(value, stamp, kpa=15., manual=ros.manual, measured=dict(sec=1, nanosec=0),
                                        stopped=ros.acknowledge and ros.confirm))

    ros.emit = emit
    return _validate_profile(doc)


def test_different_arrival_times_of_same_measurement_keep_last_complete_frame(ros):
    with RosPort(_bench(ros, echo=True), "demo", output=True) as port:
        _arm(port)
        ros.pause = True
        first, recording, _ = port.sample()
        before = recording["samples"][0]

        def send(name, measurement, **flags):
            ros.callbacks[name](_packet(.4, time.monotonic(), measured=dict(sec=measurement, nanosec=0),
                                        kpa=42., **flags))

        send("/q1", 2, manual=True)
        pending, recording, _ = port.sample()
        assert pending.stamp == first.stamp and pending.takeover
        assert recording["samples"][0] == before
        send("/q1", 3)
        send("/q2", 3)
        health, recording, _ = port.sample()
        assert health.inputs_fresh and health.stamp > first.stamp
        assert recording["samples"][0]["joint_state"]["meas_stamp"]["sec"] == 3
        send("/q1", 4)
        send("/q2", 5)
        with pytest.raises(AdapterError, match="inconsistent meas_stamp"):
            port.sample()


@pytest.mark.parametrize("silent", ["/q1", "/q2"])
def test_topic_watchdogs_advance_independently_of_the_aligned_snapshot(ros, silent):
    from omo.real import ros_port

    profile = _bench(ros, receipt=True)
    with RosPort(profile, "demo", output=True) as port:
        guard = _arm(port).guard
        ros.pause = True
        first, before, _ = port.sample()
        assert set(dict(first.topic_receipts)) == {"/q1", "/q2"}  # pressure shares /q1
        guard.health_s = .04
        start = time.monotonic()
        now = start + .10
        guard.clock = lambda: now
        with pytest.MonkeyPatch.context() as patch:
            patch.setattr(ros_port, "time", SimpleNamespace(monotonic=guard.clock))
            ros.callbacks["/q1"](_packet(.3, kpa=12.))
            now += .02
            ros.callbacks["/q2"](_packet(.4, kpa=12.))
            health, observation, _ = port.sample()
            assert observation["samples"] != before["samples"]
            assert port.input_times.skew_ms == pytest.approx(20.)
            assert len(port.input_times.topics) == 2
            assert dict(health.topic_receipts) == pytest.approx({"/q1": start + .10, "/q2": start + .12})
            guard.tick(health)
            assert guard.phase == "armed"
            now += .045
            ros.callbacks["/q2" if silent == "/q1" else "/q1"](_packet(.2, kpa=8.))
            guard.tick(port.sample()[0])
            assert guard.phase == "fault"
            assert f"sender health stale on {silent}" in guard.reason
            assert "limit 40.000 ms" in guard.reason


def test_duplicate_physical_stamp_cannot_refresh_one_topic(ros):
    with RosPort(_bench(ros), "demo", output=True) as port:
        _arm(port)
        ros.pause = True
        health, _, _ = port.sample()
        old = dict(health.topic_receipts)
        first = port._latest["inputs.q1"]
        ros.callbacks["/q1"](first[2])
        ros.callbacks["/q2"](_packet(.3, time.monotonic()))
        updated = dict(port.sample()[0].topic_receipts)
        assert updated["/q1"] == old["/q1"]
        assert updated["/q2"] > old["/q2"]


def test_monitor_no_imu_maps_scalar_joints_and_named_sensor(ros):
    profile = _bench(ros)
    with RosPort(profile, "demo") as port:
        reading = port.read()
        assert reading.calibrated and not reading.warnings
        assert reading.state.imu is None and len(reading.state.inputs) == 1
        assert reading.state.measurements == {"pressure": (15.,)}
        assert json.loads(json.dumps(packet(reading.state)))["measurements"] == {"pressure": [15.]}
        assert [j.position for j in reading.state.joints] == pytest.approx([.1, .3])
        assert len(ros.callbacks) == 2
        ros.publishers["/q2"] = []
        with pytest.raises(AdapterError):
            port.read()


@pytest.mark.parametrize("receipt", [False, True])
def test_supervised_split_feedback_and_commands_without_imu(ros, receipt):
    profile = _bench(ros, split_outputs=True, receipt=receipt)
    with RosPort(profile, "demo", output=True) as port:
        sender = _arm(port)
        health, recording, stamp = port.sample()
        assert health.inputs_fresh
        assert map_recording(port.manifest, "demo", recording)[0].measurements == {"pressure": (15.,)}
        frame = control(target_id="demo", expires_at=time.monotonic() + .2)
        sent = sender.tick(health, recording=recording, stamp=stamp, frame=frame)
        assert sent.sequence == 1
        assert [msg["name"] for msg in ros.calls[-2:]] == ["A", "B"]
        assert all(msg["sequence"] == 1 for msg in ros.calls[-2:])


def test_inspect_recording_round_trip_checks_all_physical_inputs(ros):
    profile = _bench(ros)
    report = describe(profile)
    report.update(action="inspect", device_id="demo")
    inspect_graph(ros, report)
    reader._sample(ros, SimpleNamespace(spin_once=lambda *a, **kw: ros.emit()), report, 3, 1.)
    assert not report["differences"]
    assert len(report["quality"]["sources"]) == 2
    recording = json.loads(json.dumps(report))
    states = map_recording(profile, "demo", recording)
    assert len(states) == 3 and states[0].measurements == {"pressure": (15.,)}
    recording["samples"][1]["sources"]["inputs.q2"]["q"] = 1.5
    with pytest.raises(AdapterError, match="inconsistent"):
        map_recording(profile, "demo", recording)


def test_documented_arm_profile_and_bidirectional_endpoints(tmp_path):
    folder = shutil.copytree(EXAMPLE, tmp_path / "arm")
    shutil.copyfile(ROOT / "docs" / "config" / "sim2real-mapped.yaml", profile_path(folder))
    profile = load_manifest(folder)
    report = describe(profile)
    assert not report["differences"]
    assert profile.input_roles == ("joint_state",)
    assert [ep["name"] for ep in report["endpoints"] if ep["direction"] == "read"] == ["/q1", "/q2"]
    assert [ep["name"] for ep in report["endpoints"] if ep["direction"] == "write"] == ["/target0", "/target1"]
    controller = folder / "controller.py"
    program = controller.read_text().replace("import PolicyController", "import concat, PolicyController")
    controller.write_text(program.replace(
        "constant([0.9, -1.4])",
        'concat([robot.joint("joint1").position(), robot.sensor_data("pressure", size=1)])',
    ))
    mapping = InputMap(report["endpoints"], report["vendor_map"])
    sample, _, _ = _snapshot(mapping, {
        "inputs.q1": dict(header=dict(stamp=10.), q=.2, dq=.1, tau=0., foot={"pressure": .125}),
        "inputs.q2": dict(header=dict(stamp=10.), q=-.25, dq=.2, tau=0.),
    })
    recording = dict(adapter=report["adapter"], model=report["model"], device_id="demo", samples=[sample])
    states = map_recording(profile, "demo", recording)
    proposal, = compute_proposals(profile, states, folder, recording=recording)
    assert proposal["action"] == pytest.approx([.25, .125])
    # Undo zero and direction for the two distinct physical outputs.
    assert proposal["command_preview"]["outputs.motor0"]["q"] == pytest.approx(.35)
    assert proposal["command_preview"]["outputs.motor1"]["q"] == pytest.approx(-.125)


def test_read_only_receipt_clock_reports_no_measured_delay(ros):
    profile = _bench(ros, receipt=True)
    report = describe(profile)
    inspect_graph(ros, report)
    reader._sample(ros, SimpleNamespace(spin_once=lambda *a, **kw: ros.emit()), report, 1, 1.)
    assert not report["differences"]
    assert report["quality"]["joint_state"]["clock"] == "receipt"
    assert report["quality"]["joint_state"]["age_ms"] is None


def test_delayed_first_write_cannot_publish_an_expired_second_command(ros):
    with RosPort(_bench(ros, split_outputs=True), "demo", output=True) as port:
        guard = _arm(port).guard
        port.sample()
        clock = Clock()
        clock.now = time.monotonic()
        guard.clock = clock
        frame = control(target_id="demo", expires_at=clock() + .04)
        guard.submit(frame, requested_at=clock())
        first, second = port._publisher.publishers.values()
        published = []

        def blocked_write(message):
            published.append(message)
            clock.sleep(.045)

        first.publish = blocked_write
        second.publish = published.append
        with pytest.raises(AuthorityError, match="interrupted after 1/2"):
            port.send(frame)
        assert len(published) == 1 and published[0]["name"] == "A"


def test_receipt_clock_ignores_implicit_sensor_time_and_checks_explicit_publication_order():
    doc = _doc()
    doc["io"]["clocks"] = None
    doc["io"]["inputs"]["q2"]["fields"]["publish_stamp"] = "publication"
    mapping = _mapping(doc)
    packets = {"inputs.q1": _packet(.1, 0.), "inputs.q2": _packet(.2, 0., publication=5.)}
    arrivals = {"inputs.q1": 10., "inputs.q2": 10.5}
    state, _, progress = mapping.assemble(packets, arrivals, receipt=True)
    assert progress == {"q2": 5.}
    assert state["stamp"] == 10. and state["latest_stamp"] == 10.5
    packets["inputs.q2"]["publication"] = 4.
    with pytest.raises(AdapterError, match="out-of-order sensor stamp"):
        mapping.assemble(packets, arrivals, receipt=True, previous=progress)
