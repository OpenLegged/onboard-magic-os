"""Real RosPort and Sender against a two-joint in-memory ROS graph only."""
from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from omo import _clock as time
from omo._errors import AdapterError, AuthorityError
from omo.adapter import load_manifest
from omo.adapter.manifest import _validate_profile
from omo.real import ros_port
from omo.real.ros_port import RosPort, require_output, ros_command
from omo.ros import runtime
from tests.omo.conftest import EXAMPLE, control, direct_document, hide_ros, stop
from tests.omo.support import Clock, _arm, _profile
from tests.omo.test_real_graph import Graph, peer


class Bench(Graph):
    def __init__(self):
        super().__init__()
        self.services.append(("/bench/stop", ["std_srvs/srv/Trigger"]))
        self.calls = []
        self.manual = self.stopped = self.acknowledge = False
        self.accept = self.confirm = True
        self.imu_valid = True
        self.ros = True
        self.pause = False
        self.pair = json.loads((EXAMPLE / "recording.json").read_text())["samples"][0]

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=time.monotonic_ns()))

    def get_fully_qualified_name(self):
        return "/bench/reader"

    def create_node(self, name, **options):
        assert name.startswith("omo_live_") and not any(options.values())
        return self

    def create_publisher(self, message, topic, qos):
        self.calls.append("publisher")
        self.publishers[topic].append(peer("reader", "example_msgs/msg/JointCommand", "RELIABLE"))
        return SimpleNamespace(publish=self.calls.append, get_subscription_count=lambda: len(self.subscribers))

    def destroy_publisher(self, _):
        self.calls.append("destroy")
        self.publishers["/bench/targets"].clear()
        return True

    def create_client(self, service, name):
        self.calls.append("client")
        assert name == "/bench/stop"
        return SimpleNamespace(wait_for_service=lambda **kw: True,
                               service_is_ready=lambda: True, call_async=self.halt)

    def halt(self, request):
        self.calls.append("stop")
        self.acknowledge = True
        return SimpleNamespace(done=lambda: True, result=lambda: {"success": self.accept})

    def emit(self):
        sec, nanosec = divmod(time.monotonic_ns(), 10**9)
        header = {"stamp": {"sec": sec, "nanosec": nanosec}}
        self.callbacks["/bench/joints"]({
            **self.pair["joint_state"], "header": header, "healthy": True, "manual": self.manual,
            "is_stopped": self.acknowledge and self.confirm,
        })
        if "/bench/imu" in self.callbacks:
            self.callbacks["/bench/imu"]({
                **self.pair["imu"], "header": header, "orientation_covariance": [0 if self.imu_valid else -1],
            })

    def spin_once(self, timeout_sec):
        time.sleep(0.002)
        if not self.pause:
            self.emit()


@pytest.fixture
def ros(monkeypatch):
    hide_ros(monkeypatch)
    monkeypatch.setattr(ros_port, "open_node", lambda *args, **kwargs: None)
    graph = Bench()
    middleware = SimpleNamespace(
        init=lambda **kw: None, create_node=graph.create_node, ok=lambda: True,
        shutdown=lambda: setattr(graph, "ros", False),
    )
    monkeypatch.setattr(ros_port, "require_ros", lambda: middleware)
    monkeypatch.setitem(sys.modules, "rclpy.executors", SimpleNamespace(
        SingleThreadedExecutor=lambda: SimpleNamespace(
            add_node=lambda n: None, spin_once=graph.spin_once, shutdown=lambda: None,
        ),
    ))
    monkeypatch.setitem(sys.modules, "rclpy.signals", SimpleNamespace(SignalHandlerOptions=SimpleNamespace(NO=0)))
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(
        DurabilityPolicy={"VOLATILE": 0, "TRANSIENT_LOCAL": 1}, QoSProfile=SimpleNamespace,
        ReliabilityPolicy={"BEST_EFFORT": 0, "RELIABLE": 1},
    ))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.convert",
                        SimpleNamespace(message_to_ordereddict=lambda m: m))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities",
                        SimpleNamespace(get_message=lambda t: dict, get_service=lambda t: SimpleNamespace(Request=dict)))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.set_message",
                        SimpleNamespace(set_message_fields=lambda dst, data: dst.update(data)))
    return graph


def test_monitor_uses_latest_calibrated_sample_and_no_writer(ros):
    with RosPort(load_manifest(EXAMPLE), "demo") as port:
        first = port.read()
        assert first.calibrated and not first.warnings
        assert [s.position for s in first.state.joints] == pytest.approx([0.1, 0.3])
        assert first.state.imu.orientation == (1, 0, 0, 0)
        time.sleep(0.035)
        assert port.read().state.sequence > first.state.sequence + 1
        with pytest.raises(AuthorityError):
            port.inspect_health()
        with pytest.raises(AuthorityError):
            port.send(control(), {})
        with pytest.raises(AuthorityError):
            port.stop(stop())
    assert not ros.calls and ros.destroyed and not ros.ros


def test_monitor_does_not_substitute_discovery_timeout(ros):
    profile = load_manifest(EXAMPLE)
    with RosPort(profile, "demo") as port:
        ros.emit()
        entries, raw = port._snapshot()
        for role, entry in entries.items():
            entries[role] = (entry[0] - port.timeout - 1, *entry[1:])
        port._snapshot = lambda after: (entries, raw)
        reading = port.read()
        assert reading.state.imu and not reading.warnings
        port._now_ns = lambda: 0
        with pytest.raises(AdapterError, match="future joint_state"):
            port.read()
    assert not ros.calls


@pytest.mark.parametrize("topic", ["/bench/joints", "/bench/imu"])
def test_startup_waits_for_ros_to_name_the_publisher(ros, monkeypatch, topic):
    driver = ros.publishers[topic][0]
    unknown = peer("_NODE_NAME_UNKNOWN_", driver.topic_type, node_namespace="_NODE_NAMESPACE_UNKNOWN_")
    samples = iter([[], [unknown], [peer("driver", driver.topic_type, node_namespace="_NODE_NAMESPACE_UNKNOWN_")]])

    def discover(name):
        if name == topic and name not in ros.callbacks:
            return next(samples, ros.publishers[name])
        return ros.publishers[name]

    monkeypatch.setattr(ros, "get_publishers_info_by_topic", discover)
    with RosPort(load_manifest(EXAMPLE), "demo") as port:
        assert port.read().state.imu is not None
        assert topic in ros.callbacks
    assert not ros.calls


def test_publisher_identity_times_out_within_shared_discovery_budget(ros, monkeypatch):
    clock = Clock()
    monkeypatch.setattr(ros_port, "time", SimpleNamespace(monotonic=clock, sleep=clock.sleep))
    ros.publishers["/bench/imu"][0].node_name = "_NODE_NAME_UNKNOWN_"
    get = ros.get_publishers_info_by_topic
    monkeypatch.setattr(ros, "get_publishers_info_by_topic", lambda name: [] if clock() < .08 else get(name))
    with RosPort(load_manifest(EXAMPLE), "demo", timeout=.15) as port:
        assert "/bench/imu: timed out" in " ".join(port.warnings)
        assert "/bench/imu" not in ros.callbacks
    assert clock() == pytest.approx(.15)
    assert list(ros.callbacks) == ["/bench/joints"]
    assert ros.destroyed and not ros.calls


def test_resolved_identity_still_has_to_match_the_manifest(ros, monkeypatch):
    clock = Clock()
    monkeypatch.setattr(ros_port, "time", SimpleNamespace(monotonic=clock, sleep=clock.sleep))
    kind = ros.publishers["/bench/joints"][0].topic_type
    samples = iter([[peer("_NODE_NAME_UNKNOWN_", kind)], [peer("driver", kind, node_namespace="/")]])
    monkeypatch.setattr(ros, "get_publishers_info_by_topic", lambda name: next(samples))
    with pytest.raises(AdapterError, match=r"expected /bench/driver, observed /driver"):
        with RosPort(load_manifest(EXAMPLE), "demo"):
            pytest.fail("wrong namespace accepted")
    assert clock.sleeps == [.04] and not ros.callbacks


@pytest.mark.parametrize("multiple", [False, True])
def test_startup_immediately_refuses_wrong_or_ambiguous_publisher(ros, monkeypatch, multiple):
    clock = Clock()
    monkeypatch.setattr(ros_port, "time", SimpleNamespace(monotonic=clock, sleep=clock.sleep))
    peers = ros.publishers["/bench/joints"]
    if multiple:
        peers.append(peer("_NODE_NAME_UNKNOWN_", peers[0].topic_type))
    else:
        peers[0].node_name = "wrong"
    reason = "exactly one ROS peer" if multiple else r"node differs.*/bench/driver.*/bench/wrong"
    with pytest.raises(AdapterError, match=reason):
        with RosPort(load_manifest(EXAMPLE), "demo"):
            pytest.fail("unexpected publisher accepted")
    assert not clock.sleeps and not ros.callbacks and not ros.calls


def test_pending_profile_only_exposes_raw_values_and_reports_missing_imu(ros):
    profile = _validate_profile(direct_document())
    profile.document["io"]["qos"]["imu"] = None
    profile.document["calibration"] = None
    profile.document["io"]["clocks"] = profile.document["io"]["freshness"] = None
    ros.imu_valid = False
    with RosPort(_validate_profile(profile.document), "another") as port:
        reading = port.read()
        assert not reading.calibrated and reading.state.imu is None
        assert [s.position for s in reading.state.joints] == pytest.approx([0.2, -0.3])
        assert "Uncalibrated" in " ".join(reading.warnings)
        assert "io.qos.imu" in " ".join(reading.warnings)
        assert "unavailable" in " ".join(reading.warnings)
    assert not ros.calls


def test_monitor_reorders_nested_joint_messages_without_waiting_for_imu(ros):
    doc = direct_document()
    doc["calibration"] = None
    doc["io"]["qos"]["joint_state"]["durability"] = "transient_local"
    doc["io"]["qos"]["imu"] = None
    spec = doc["io"]["joint_state"]
    spec["fields"].update(stamp="header.meas_stamp", items="joints")
    spec["type"] = "example_msgs/msg/JointStateArray"
    driver = ros.publishers["/bench/joints"][0]
    driver.topic_type = spec["type"]
    driver.qos_profile.durability.name = "TRANSIENT_LOCAL"

    def emit():
        sec, ns = divmod(time.monotonic_ns(), 10**9)
        ros.callbacks["/bench/joints"]({
            "header": {"meas_stamp": {"sec": sec, "nanosec": ns}},
            "joints": [{"name": n, "position": v, "velocity": .5, "effort": -.2}
                       for n, v in (("B", .2), ("A", -.3))],
        })

    ros.emit = emit
    with RosPort(_validate_profile(doc), "demo") as port:
        reading = port.read()
        assert [joint.position for joint in reading.state.joints] == pytest.approx([-.3, .2])
        assert not reading.calibrated and not reading.state.imu
        assert "waiting" in " ".join(reading.warnings)
    assert not ros.calls


@pytest.mark.parametrize("defect", ["node", "unknown", "type", "qos", "multiple"])
def test_refuses_ambiguous_inputs_and_endpoint_drift(ros, monkeypatch, defect):
    with RosPort(load_manifest(EXAMPLE), "demo") as port:
        port.read()
        lookups = []
        get = ros.get_publishers_info_by_topic

        def lookup(name):
            lookups.append(name)
            return get(name)

        monkeypatch.setattr(ros, "get_publishers_info_by_topic", lookup)
        peers = ros.publishers["/bench/joints"]
        if defect == "node":
            peers[0].node_name = "different"
        elif defect == "unknown":
            peers[0].node_name = "_NODE_NAME_UNKNOWN_"
        elif defect == "type":
            peers[0].topic_type = "foo/msg/Other"
        elif defect == "qos":
            peers[0].qos_profile.reliability.name = "RELIABLE"
        else:
            peers.append(peers[0])
        with pytest.raises(AdapterError):
            port.read()
        assert lookups == ["/bench/joints"]
    assert not ros.calls


@pytest.mark.parametrize("field", ["ttl_s", "health_s", "target_timeout_s"])
@pytest.mark.parametrize("bad", [0, -.1, False, True, float("nan"), float("inf"), None])
def test_watchdog_requires_positive_duration_when_set(field, bad):
    profile = _profile()
    profile.document["protection"]["sender_watchdog"][field] = bad
    with pytest.raises(AdapterError, match=field):
        require_output(profile, "demo")


@pytest.mark.parametrize("field", [None, "ttl_s", "health_s", "target_timeout_s"])
def test_watchdog_no_implicit_time_limits(field):
    profile = _profile()
    watchdog = {field: .15} if field else {}
    profile.document["protection"]["sender_watchdog"] = watchdog
    profile.document["io"]["freshness"] = None
    live = require_output(profile, "demo").document
    assert live["protection"]["sender_watchdog"] == watchdog
    assert live["io"]["freshness"] is None


def test_accepts_old_updating_ros_samples_through_first_publish(ros):
    profile = _profile()
    # Keep receiving aligned, progressing joint and IMU samples with a one-second delay.
    ros.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=time.monotonic_ns() + 10**9))
    with RosPort(profile, "demo", output=True) as port:
        sender = _arm(port)
        health, recording, stamp = port.sample()
        assert health.inputs_fresh
        assert time.monotonic() - port._oldest < .3
        assert port._now_ns() * 1e-9 - port._oldest >= 1
        frame = control(target_id="demo", expires_at=time.monotonic() + .2)
        sent = sender.tick(health, recording=recording, stamp=stamp, frame=frame)
        assert sent.sequence == 1 and port.publish_attempted
        assert ros.calls[-1]["name"] == ["B", "A"]


def test_preserves_skew_and_joint_health_on_receipt_clock(ros):
    profile = _profile()
    profile.document["io"]["clocks"] = None
    with RosPort(profile, "demo", output=True) as port:
        guard = _arm(port).guard
        entries, raw = port._snapshot()
        joint_rx = entries["joint_state"][0]
        entries["imu"] = (joint_rx - 1, *entries["imu"][1:])
        raw["received_by_role_s"]["imu"] = joint_rx - 1
        raw["received_s"] = joint_rx
        port._snapshot = lambda after: (entries, raw)
        health, _, _ = port.sample()
        assert health.inputs_fresh and health.stamp == joint_rx
        assert port._oldest == joint_rx - 1
        assert port.input_times.skew_ms == pytest.approx(1000.)
        assert dict(health.topic_receipts)["/bench/imu"] == joint_rx - 1
        guard.clock = lambda: joint_rx + guard.health_s + .001
        guard.tick(health)
        assert guard.phase == "fault" and "sender health stale" in guard.reason
        assert not port.publish_attempted


def test_republished_imu_reuses_original_sample_and_receipt_until_stamp_advances(ros):
    profile = _profile()
    profile.document["io"]["clocks"] = None
    profile.document["io"]["imu"]["fields"]["publish_stamp"] = "header.stamp"
    with RosPort(profile, "demo", output=True) as port:
        sender = _arm(port)
        ros.pause = True
        ros.emit()
        _, recording, stamp = port.sample()
        first = recording["samples"][0]
        imu = sender.read_sample(recording, stamp)[0].imu
        received = first["received_by_role_s"]["imu"]
        for _ in range(2):
            ros.callbacks["/bench/imu"](dict(first["imu"]))
            assert port._latest["imu"][0] > received
            health, recording, stamp = port.sample()
            assert health.inputs_fresh
            sample = recording["samples"][0]
            assert sample["received_by_role_s"]["imu"] == received
            assert sample["received_s"] == first["received_s"]
            assert sender.read_sample(recording, stamp)[0].imu is imu

        ros.emit()
        _, recording, stamp = port.sample()
        assert recording["samples"][0]["received_by_role_s"]["imu"] > received
        assert sender.read_sample(recording, stamp)[0].imu is not imu
        ros.callbacks["/bench/imu"](first["imu"])
        with pytest.raises(AdapterError, match="imu: .*out-of-order"):
            port.sample()


def test_republished_joints_reuse_measurement_without_renewal_or_hiding_takeover(ros):
    profile = _profile()
    profile.document["io"]["clocks"] = None
    profile.document["io"]["joint_state"]["fields"]["publish_stamp"] = "header.stamp"
    with RosPort(profile, "demo", output=True) as port:
        sender = _arm(port)
        ros.pause = True
        ros.emit()
        original, recording, stamp = port.sample()
        first = recording["samples"][0]
        joints = sender.read_sample(recording, stamp)[0].joints
        for manual, healthy in ((False, True), (True, True), (False, False)):
            ros.callbacks["/bench/joints"](dict(first["joint_state"], position=[9., 9.],
                                               manual=manual, healthy=healthy))
            health, recording, stamp = port.sample()
            assert health.stamp == original.stamp < port._latest["joint_state"][0]
            assert health.takeover == manual and health.device_ok == healthy
            sample = recording["samples"][0]
            assert sample.joint_sequence == first.joint_sequence
            assert sample["joint_state"] == first["joint_state"]
            assert sender.read_sample(recording, stamp)[0].joints is joints
        ros.emit()
        assert port.sample()[0].stamp > original.stamp
        ros.callbacks["/bench/joints"](first["joint_state"])
        with pytest.raises(AdapterError, match="joint_state: .*out-of-order"):
            port.sample()


def test_native_status_read_does_not_fetch_or_revalidate_payload(ros):
    port = RosPort(_profile(), "demo", output=True)
    api = Mock()
    port._node = SimpleNamespace(handle="node", api=api)
    port._stream = port._guard = port._thread = object()
    port._transport = SimpleNamespace(native=True)
    port._inputs = {"joint_state": None, "imu": None}
    api.stream_feedback.return_value = 13.
    health = port.stream_health()
    assert health.stamp == 13. and health.inputs_fresh and health.device_ok and not health.takeover
    api.stream_sample.assert_not_called()
    api.stream_sample.return_value = ((13., 0, ros.pair["joint_state"], 2), (12.99, 0, ros.pair["imu"], 1))
    port._pair = Mock(side_effect=AssertionError("unnecessary Python pair check"))
    assert port.sample()[0] == health
    api.stream_sample.assert_called_once_with("node")
    api.stream_feedback.side_effect = RuntimeError("manual takeover")
    with pytest.raises(RuntimeError, match="manual takeover"):
        port.stream_health()


def test_asynchronous_topics_use_latest_values_until_independent_health_expires(ros):
    profile = _profile()
    profile.document["io"]["clocks"] = None
    with RosPort(profile, "demo", output=True) as port:
        guard = _arm(port).guard
        ros.pause = True
        ros.emit()
        first, recording, _ = port.sample()
        pair = recording["samples"][0]
        # Advance a local clock, without depending on wall-clock scheduling.
        now = first.stamp + .03
        entry = port._latest["joint_state"]
        joint = dict(pair["joint_state"], header={"stamp": 1.e9})
        port._latest["joint_state"] = (now, entry[1], joint, entry[3] + 1)
        with pytest.MonkeyPatch.context() as patch:
            patch.setattr(ros_port, "time", SimpleNamespace(monotonic=lambda: now))
            health, recording, _ = port.sample()
            assert health.stamp == now and health.inputs_fresh
            assert recording["samples"][0]["joint_state"] == joint
            assert recording["samples"][0]["imu"] == pair["imu"]
            assert port.input_times.skew_ms > 20
            # Damping follows joints only and never goes back to the prior pair.
            assert port.damping_health().stamp == now
            # IMU updates do not change the joint receipt time.
            entry = port._latest["imu"]
            imu = dict(pair["imu"], header={"stamp": 1.e9})
            port._latest["imu"] = (now, entry[1], imu, entry[3] + 1)
            fresh, recording, _ = port.sample()
            sample = recording["samples"][0]
            assert fresh.stamp == now
            assert sample["joint_state"] == joint and sample["imu"] == imu
            # IMU alone advances, but cannot renew the aligned pair.
            now += guard.health_s + .001
            imu = dict(imu, header={"stamp": 1.e9 + 1})
            port._latest["imu"] = (now, entry[1], imu, entry[3] + 2)
            health, _, _ = port.sample()
            assert health.stamp == fresh.stamp
            guard.clock = lambda: now
            guard.tick(health)
            assert guard.phase == "fault" and "sender health stale" in guard.reason


def test_never_accepts_future_measurements(ros):
    profile = _profile()
    with RosPort(profile, "demo", output=True) as port:
        guard = _arm(port).guard
        port.sample()
        frame = control(target_id="demo", expires_at=time.monotonic() + .2)
        guard.submit(frame)
        port._now_ns = lambda: round((port._oldest - 1) * 1e9)
        with pytest.raises(AuthorityError, match="future measurement before publish"):
            port.send(frame)
        health, _, _ = port.sample()
        assert not health.inputs_fresh and "future measurement" in health.input_issue
        assert not port.publish_attempted


def test_output_rejects_pending_or_wrong_device_before_ros():
    profile = _validate_profile(direct_document())
    profile.document["limits"]["effort"] = None
    profile = _validate_profile(profile.document)
    with pytest.raises(AdapterError, match="pending") as error:
        RosPort(profile, "demo", output=True)
    missing = str(error.value).split(": ", 1)[1].split(", ")
    assert set(profile.for_live("demo").output_pending).issubset(missing)
    assert "protection.sender_watchdog" not in missing
    assert not {"behaviors.standby", "behaviors.stop", "behaviors.stand", "selfcheck"}.intersection(missing)
    assert "limits.effort" in missing
    assert not any("stop" in key for key in missing)
    assert not {"io.joint_state.fields.device_ok", "io.joint_state.fields.manual_takeover"}.intersection(missing)
    assert len(set(missing)) == len(missing)
    with pytest.raises(AdapterError, match="device_id"):
        RosPort(_profile(), "not-demo", output=True)


def test_only_matching_supervised_writes_and_writer_withdrawal(ros):
    with RosPort(_profile(), "demo", output=True) as port:
        assert not ros.calls
        sender = _arm(port)
        health, recording, stamp = port.sample()
        frame = control(target_id="demo", expires_at=time.monotonic() + 0.2)
        sent = sender.tick(health, recording=recording, stamp=stamp, frame=frame)
        assert sent.sequence == 1
        assert ros.calls[-1]["name"] == ["B", "A"]
        assert ros.calls[-1]["position"] == pytest.approx([0.0, 0.1])
        with pytest.raises(AuthorityError):
            port.send(sent, ros.calls[-1])
        sender.tick(frame=stop(target_id="demo"))
        assert not sender.guard.stop_confirmed and sender.guard.phase == "releasing"
        assert port._publisher is None
    assert ros.calls[-1] == "destroy" and "stop" not in ros.calls


@pytest.mark.parametrize("expired", ["command", "measurement"])
def test_encoding_rejects_expired_command_but_not_old_measurement(ros, expired):
    with RosPort(_profile(), "demo", output=True) as port:
        guard = _arm(port).guard
        port.sample()
        clock = Clock()
        guard.clock = clock
        clock.now = time.monotonic()
        start = clock()
        frame = control(target_id="demo", expires_at=start + .040)
        guard.submit(frame, requested_at=start)
        build = port._build_command

        def encode(values):
            output = build(values)
            clock.sleep(.045 if expired == "command" else .010)
            return output

        port._build_command = encode
        port._now_ns = lambda: round((port._oldest + .107) * 1e9)
        if expired == "command":
            with pytest.raises(AuthorityError) as error:
                port.send(frame)
            assert "command expired (elapsed 45.000 ms, limit 40.000 ms, overdue 5.000 ms)" in str(error.value)
            assert not port.publish_attempted and not any(isinstance(item, dict) for item in ros.calls)
        else:
            assert port.send(frame) and port.publish_attempted


@pytest.mark.parametrize("legacy", [False, True])
def test_on_stop_does_not_depend_on_a_ros_service_or_receipt(ros, legacy):
    doc = _profile().document
    del doc["io"]["services"]["stop"]
    if legacy:
        doc["protection"]["stop_receipt"].update(verified=False, timeout_s=None)
        doc["io"]["joint_state"]["fields"]["stopped"] = "does_not_exist"
    else:
        del doc["protection"]["stop_receipt"]
        del doc["io"]["joint_state"]["fields"]["stopped"]
    ros.services = [pair for pair in ros.services if pair[0] != "/bench/stop"]
    with RosPort(_validate_profile(doc), "demo", output=True) as port:
        sender = _arm(port)
        sender.tick(frame=stop(target_id="demo"))
        assert sender.guard.phase == "releasing" and not sender.guard.stop_confirmed
        assert ros.calls == ["publisher", "destroy"]


def test_lost_exclusivity_blocks_writes(ros):
    with RosPort(_profile(), "demo", output=True) as port:
        sender = _arm(port)
        health, recording, stamp = port.sample()
        ros.publishers["/bench/targets"].append(peer("other", "example_msgs/msg/JointCommand"))
        with pytest.raises(AuthorityError, match="exclusive"):
            sender.tick(health, recording=recording, stamp=stamp,
                        frame=control(target_id="demo", expires_at=time.monotonic() + .1))
        assert not sender.guard.stop_confirmed
    assert ros.calls == ["publisher"]


def test_recorder_allowed_only_alongside_configured_driver(ros):
    ros.subscribers.insert(0, peer("recorder", "example_msgs/msg/JointCommand"))
    with RosPort(_profile(), "demo", output=True) as port:
        _arm(port)
        assert port.sample()[0].inputs_fresh
        ros.subscribers.pop()
        with pytest.raises(AdapterError, match="exactly one ROS peer"):
            port.sample()


def test_ros_environment_uses_board_setting_as_one_literal_argument(tmp_path, monkeypatch):
    hide_ros(monkeypatch)  # The run process must source what this interpreter cannot load.
    argv = ["python", "-m", "omo.real.live", "project"]
    setup = tmp_path / "custom workspace; touch file"
    setup.touch()
    monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
    command = ros_command(argv)
    assert command[-len(argv):] == argv
    assert command[-len(argv)-1] == str(setup) and str(setup) not in command[3]
    monkeypatch.setenv("OMO_ROS_SETUP", "relative/path")
    with pytest.raises(AdapterError):
        ros_command(argv)


def test_run_command_starts_python_directly_when_this_environment_loads_ros(tmp_path, monkeypatch):
    """The run process inherits this environment; a setup script would only repeat it."""
    hide_ros(monkeypatch)
    setup = tmp_path / "setup.bash"
    setup.touch()
    monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
    monkeypatch.setenv("ROS_DISTRO", "humble")
    monkeypatch.setitem(sys.modules, "rclpy", object())
    argv = [sys.executable, "-u", "-m", "omo.real.live", "drive", "project", "demo", "{}"]
    assert ros_command(argv) == argv
    # The selected version decides what must load, not merely some ROS.
    monkeypatch.setenv("OMO_ROS_VERSION", "1")
    command = ros_command(argv)
    assert command[0] == "/bin/bash" and command[-len(argv):] == argv
    monkeypatch.delenv("OMO_ROS_VERSION")
    monkeypatch.setitem(sys.modules, "rclpy", None)
    command = ros_command(argv)
    assert command[0] == "/bin/bash" and command[-len(argv)-1] == str(setup)


def test_ros_distro_alone_never_skips_the_setup_script(monkeypatch):
    hide_ros(monkeypatch)
    monkeypatch.setenv("ROS_DISTRO", "humble")
    monkeypatch.setattr(Path, "is_file", lambda _: True)
    command = ros_command(["python", "-m", "omo.real.live", "observe", "project", "demo"])
    assert command[0] == "/bin/bash"
    assert command[command.index("omo-ros") + 1] == "/opt/ros/humble/setup.bash"


def test_broken_ros_runtime_keeps_the_setup_attempt(tmp_path, monkeypatch):
    hide_ros(monkeypatch)
    setup = tmp_path / "setup.bash"
    setup.touch()
    monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
    monkeypatch.setattr(runtime, "import_module", Mock(
        side_effect=ModuleNotFoundError("incompatible ROS Python extension", name="rclpy._rclpy")))
    command = ros_command(["python", "-m", "omo.real.live", "observe", "project", "demo"])
    assert command[0] == "/bin/bash" and command[command.index("omo-ros") + 1] == str(setup)


def test_local_time_does_not_refresh_a_republished_packet(ros):
    doc = _profile().document
    doc["io"]["joint_state"]["fields"].update(publish_stamp="publication")
    doc["io"]["clocks"] = None
    ros.pair["joint_state"]["publication"] = {"sec": 123, "nanosec": 0}
    with RosPort(_validate_profile(doc), "demo", output=True) as port:
        with pytest.raises(AdapterError, match="joint_state.*repeated"):
            port.inspect_health()
    assert not any(isinstance(action, dict) for action in ros.calls)


def test_receipt_time_never_substitutes_a_ros_measurement_stamp(ros):
    doc = _profile().document
    doc["io"]["joint_state"]["fields"].update(stamp="measured", publish_stamp="header.stamp")
    ros.pair["joint_state"]["measured"] = {"sec": 0, "nanosec": 0}
    with RosPort(_validate_profile(doc), "demo", output=True) as port:
        _, health = port.inspect_health()
        assert not health.inputs_fresh
    assert not any(isinstance(action, dict) for action in ros.calls)


def test_discovered_imu_qos_then_lost_imu_leaves_joint_readings_intact(ros):
    doc = _profile().document
    doc["io"]["qos"]["imu"] = None
    doc["io"]["clocks"] = None
    profile = _validate_profile(doc)
    assert not require_output(profile, "demo").output_pending
    with RosPort(profile, "demo") as port:
        ros.emit()
        assert port.read().state.imu
        ros.publishers["/bench/imu"].clear()
        reading = port.read()
        assert reading.available and reading.state.joints and reading.state.imu is None
        ros.manual = True
        ros.emit()
        assert not port.read().available
    assert not ros.calls


def test_discover_qos_for_each_unique_input_and_output(ros, monkeypatch):
    from omo.adapter.manifest import read_yaml, validate_manifest

    path = EXAMPLE / "config/sim2real.yaml"
    doc = read_yaml(path)
    for binding in doc["io"]["inputs"].values():
        binding.pop("qos")
    doc["io"]["outputs"]["motors"]["qos"] = {"depth": 3}
    manifest = validate_manifest(doc, path=path)
    publisher = ros.create_publisher
    published_qos = []

    def record(command, topic, qos):
        published_qos.append(qos)
        return publisher(command, topic, qos)

    monkeypatch.setattr(ros, "create_publisher", record)
    with RosPort(manifest, "demo", output=True) as port:
        assert all(spec["qos"]["reliability"] == "best_effort" for spec in port._inputs.values())
        port.inspect_health()
        assert [(q.depth, q.reliability, q.durability) for q in published_qos] == [(3, 1, 0)]
    assert "reliability" not in manifest.document["io"]["outputs"]["motors"]["qos"]


@pytest.mark.parametrize("problem", ["ambiguous", "latched", "override"])
def test_optional_qos_never_selects_an_ambiguous_or_conflicting_driver(ros, problem):
    from omo.adapter.manifest import read_yaml, validate_manifest

    path = EXAMPLE / "config/sim2real.yaml"
    doc = read_yaml(path)
    output = doc["io"]["outputs"]["motors"]
    del output["qos"]
    if problem == "ambiguous":
        ros.subscribers *= 2
    elif problem == "latched":
        ros.subscribers[0].qos_profile.durability.name = "TRANSIENT_LOCAL"
    else:
        output["qos"] = {"reliability": "best_effort"}
    with RosPort(validate_manifest(doc, path=path), "demo", output=True) as port:
        with pytest.raises(AdapterError, match="ambiguous receiver|durability|reliability"):
            port.inspect_health()
    assert not ros.calls


@pytest.mark.parametrize("output", [False, True])
def test_default_receipt_clock_accepts_repeated_zero_header_times(ros, output):
    profile = _profile()
    profile.document["io"]["clocks"] = None

    def emit():
        header = {"stamp": {"sec": 0, "nanosec": 0}}
        ros.callbacks["/bench/joints"](dict(ros.pair["joint_state"], header=header,
                                             healthy=True, manual=False, is_stopped=False))
        ros.callbacks["/bench/imu"](dict(ros.pair["imu"], header=header))

    ros.emit = emit
    with RosPort(profile, "demo", output=output) as port:
        if output:
            sender = _arm(port)

        def read():
            if output:
                health, recording, stamp = port.sample()
                assert health.inputs_fresh
                return sender.read_sample(recording, stamp)[0]
            return port.read().state

        ros.pause = True
        ros.emit()
        first = read()
        ros.emit()
        latest = read()
        assert latest.imu is not None and latest.stamp > first.stamp > 0
        assert port.input_times.clock == "receipt"
        assert latest.stamp == dict((k, rx) for k, rx, _, _ in port.input_times.topics)["/bench/joints"]
