"""Bare ROS 2 inputs and outputs, with no ROS installation or hardware."""
import shutil
from unittest.mock import Mock

import pytest
import yaml

from omo import _clock as time
from omo import authority
from omo._errors import AdapterError, AuthorityError, ManifestError
from omo.adapter import load_manifest
from omo.real import damping, describe, inspect_graph, reader, ros_port
from omo.real.ros_port import RosPort, _match, require_output
from omo.real.samples import _check_capture
from omo.ros import native
from tests.omo.conftest import EXAMPLE, ROOT, control, profile_path
from tests.omo.support import _arm
from tests.omo.test_native_ros import api as api
from tests.omo.test_real_graph import Graph, peer
from tests.omo.test_real_graph import fake_ros as fake_ros
from tests.omo.test_ros_port import ros as ros

MARK = "_CREATED_BY_BARE_DDS_APP_"
TOPIC = "/bench/joints"
TYPE = "sensor_msgs/msg/JointState"


def bare(spec):
    spec.pop("node")
    spec["source"] = "bare_dds"


@pytest.fixture
def project(tmp_path):
    path = shutil.copytree(EXAMPLE, tmp_path / "arm")
    doc = yaml.safe_load(profile_path(path).read_text())
    bare(doc["io"]["inputs"]["joints"])
    profile_path(path).write_text(yaml.safe_dump(doc))
    return path


def test_capture_and_replay_source(project, fake_ros):
    manifest = load_manifest(project)
    report = dict(describe(manifest), action="inspect")
    fake_ros.publishers[TOPIC] = [peer(MARK, TYPE, node_namespace=MARK)]
    reader.read_ros(report, samples=1, timeout=1)
    assert not report["differences"] and len(report["samples"]) == 1
    ep = report["endpoints"][0]
    assert ep["node"] is None and ep["source"] == "bare_dds"
    io = manifest.document["io"]
    _check_capture(report, io, manifest.input_roles)
    ep["observed"][0].pop("source")
    with pytest.raises(AdapterError, match="recorded ROS source"):
        _check_capture(report, io, manifest.input_roles)


def test_monitor_stays_passive(project, ros):
    manifest = load_manifest(project)
    ros.publishers[TOPIC] = [peer(MARK, TYPE, node_namespace=MARK)]
    with RosPort(manifest, "demo") as port:
        assert port.read().state.imu
        ros.publishers[TOPIC] = [peer("driver", TYPE)]
        with pytest.raises(AdapterError, match="node differs"):
            port.read()
    assert not ros.calls


@pytest.mark.parametrize("offline_at_start", [True, False])
def test_monitor_keeps_joints_without_optional_bare_imu(project, ros, offline_at_start):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    bare(doc["io"]["inputs"]["imu"])
    path.write_text(yaml.safe_dump(doc))
    ros.publishers[TOPIC] = [peer(MARK, TYPE, node_namespace=MARK)]
    imu = ros.publishers["/bench/imu"] = [peer(MARK, "sensor_msgs/msg/Imu", node_namespace=MARK)]
    if offline_at_start:
        imu.clear()
    with RosPort(load_manifest(project), "demo", timeout=.15) as port:
        if not offline_at_start:
            assert port.read().state.imu is not None
            imu.clear()
        reading = port.read()
        assert reading.state.imu is None
        assert [j.position for j in reading.state.joints] == pytest.approx([.1, .3])
        assert any(w.startswith("imu:") for w in reading.warnings)
    assert not ros.calls


@pytest.mark.parametrize("defect", ["missing", "multiple", "normal", "name", "namespace", "unknown",
                                    "type", "qos", "durability", "ros1", "named_expected"])
def test_graph_and_runtime_agree(project, defect):
    graph = Graph()
    p = peer(MARK, TYPE, node_namespace=MARK)
    peers = graph.publishers[TOPIC] = [p]
    if defect == "missing":
        peers.clear()
    elif defect == "multiple":
        peers.append(peer("driver", TYPE))
    elif defect == "normal":
        peers[0] = peer("device_manager_node", TYPE, node_namespace="/")
    elif defect == "name":
        p.node_name = "driver"
    elif defect == "namespace":
        p.node_namespace = "/"
    elif defect == "unknown":
        p.node_name, p.node_namespace = "_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_"
    elif defect == "type":
        p.topic_type = "other/msg/State"
    elif defect == "qos":
        p.qos_profile.reliability.name = "RELIABLE"
    elif defect == "durability":
        p.qos_profile.durability.name = "UNKNOWN"
    elif defect == "ros1":
        p.ros_version = 1
    report = describe(load_manifest(EXAMPLE if defect == "named_expected" else project))
    inspect_graph(graph, report)
    assert report["differences"]
    with pytest.raises(AdapterError):
        _match(report["endpoints"][0], peers)


@pytest.mark.parametrize("bad", ["unknown", "null", "both", "missing", "outputs", "services", "placeholder"])
def test_invalid_yaml(project, bad):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    spec = doc["io"]["inputs"]["joints"]
    if bad == "outputs":
        doc["io"]["outputs"]["motors"]["source"] = "bare_dds"  # node and source together
    elif bad == "services":
        bare(next(iter(doc["io"][bad].values())))
    elif bad == "both":
        spec["node"] = None
    elif bad == "missing":
        spec.pop("source")
    elif bad == "placeholder":
        spec.pop("source")
        spec["node"] = "/" + MARK
    else:
        spec["source"] = None if bad == "null" else "auto"
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError):
        load_manifest(project)


@pytest.mark.parametrize("first, second", [("q1", "pressure"), ("pressure", "q1")])
def test_shared_mapped_topic_requires_same_source(project, first, second):
    doc = yaml.safe_load((ROOT / "docs/config/sim2real-mapped.yaml").read_text())
    inputs = doc["io"]["inputs"]
    bare(inputs[first])
    path = profile_path(project)
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError, match="conflicting shared topic"):
        load_manifest(project)
    bare(inputs[second])
    path.write_text(yaml.safe_dump(doc))
    ep = next(e for e in describe(load_manifest(project))["endpoints"] if e["name"] == "/q1")
    assert set(ep["bindings"]) == {"pressure", "q1"}
    assert _match(ep, [peer(MARK, ep["type"], "RELIABLE", MARK)]) == {
        "depth": 1, "reliability": "reliable", "durability": "volatile"}


@pytest.mark.parametrize("native", [True, False])
def test_lowstate_discovery_with_and_without_ros_node(project, native):
    kind = "unitree_go/msg/LowState"
    spec = dict(topic="/lowstate", type=kind, qos=dict(reliability="reliable", durability="volatile"),
                fields=dict(items="motor_state", position="q", velocity="dq", effort="tau_est"))
    spec.update({"source": "bare_dds"} if native else {"node": "/device_manager_node"})
    profile_path(project).write_text(yaml.safe_dump({"io": {"inputs": {"feedback": spec}}}))
    report = describe(load_manifest(project))
    graph = Graph()
    graph.get_node_names_and_namespaces = lambda: [] if native else [("device_manager_node", "/")]
    peers = graph.publishers["/lowstate"] = [
        peer(MARK if native else "device_manager_node", kind, "RELIABLE", MARK if native else "/")]
    inspect_graph(graph, report)
    assert not report["differences"]
    assert _match(report["endpoints"][0], peers)["reliability"] == "reliable"


@pytest.fixture
def duplex(project):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["io"].pop("services")
    doc["lifecycle"]["on_start"] = [{"command": ["up", "driver"]}]
    bare(doc["io"]["outputs"]["motors"])
    path.write_text(yaml.safe_dump(doc))
    return load_manifest(project)


@pytest.fixture
def python_driver(ros):
    publisher = peer(MARK, TYPE, node_namespace=MARK)
    receiver = peer(MARK, "example_msgs/msg/JointCommand", "RELIABLE", MARK)
    publisher.endpoint_gid = list(range(24))
    receiver.endpoint_gid = list(range(16, 32))
    ros.publishers[TOPIC] = [publisher]
    ros.subscribers = [receiver]
    return ros


@pytest.mark.parametrize("changed", ["publisher", "receiver"])
def test_rclpy_controls_and_detects_replaced_peer(duplex, python_driver, changed):
    ros = python_driver
    with RosPort(duplex, "demo", output=True) as port:
        assert not port._transport.native
        sender = _arm(port)
        health, recording, stamp = port.sample()
        frame = control(target_id="demo", expires_at=time.monotonic() + .2)
        sender.tick(health, recording=recording, stamp=stamp, frame=frame)
        assert ros.calls[-1]["name"] == ["A", "B"]
        endpoint = ros.publishers[TOPIC][0] if changed == "publisher" else ros.subscribers[0]
        endpoint.endpoint_gid[0] ^= 1
        with pytest.raises(AdapterError, match="DDS endpoint changed"):
            port.sample()
        assert len([call for call in ros.calls if isinstance(call, dict)]) == 1


def test_old_extension_falls_back_before_opening_node(duplex, python_driver, monkeypatch):
    legacy = Mock(spec=["open_node"])
    monkeypatch.setattr(native, "import_module", lambda name: legacy)
    monkeypatch.setattr(ros_port, "open_node", native.open_node)
    with RosPort(duplex, "demo", output=True) as port:
        port.inspect_health()
        assert not port._transport.native
    legacy.open_node.assert_not_called()


@pytest.mark.parametrize("gid", [None, [0] * 24, [1] * 15, [256] * 16])
def test_rclpy_rejects_missing_or_invalid_identity(duplex, python_driver, gid):
    python_driver.publishers[TOPIC][0].endpoint_gid = gid
    with pytest.raises(AdapterError, match="identity"):
        with RosPort(duplex, "demo", output=True):
            pytest.fail("unexpected output port")
    assert not python_driver.calls


def test_rclpy_hil_exit_sends_approved_damping(project, duplex, python_driver):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["lifecycle"]["on_stop"] = [dict(action="damping", kd=.7, duration_s=.05)]
    path.write_text(yaml.safe_dump(doc))
    profile = load_manifest(project)
    damping._finish_hil(project, "demo", profile.lifecycle.damping_profile_sha256)
    frames = [call for call in python_driver.calls if isinstance(call, dict)]
    assert len(frames) >= 2
    assert all(frame["damping"] == [.7, .7] and frame["stiffness"] == [0., 0.] for frame in frames)
    assert python_driver.calls[-1] == "destroy"


def test_hil_damping_keeps_device_and_approval_checks(project, duplex):
    with pytest.raises(AdapterError, match="no approved damping action"):
        damping.require_damping(duplex, "demo")

    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["lifecycle"]["on_stop"] = [dict(action="damping", kd=.7, duration_s=.2)]
    path.write_text(yaml.safe_dump(doc))
    profile = load_manifest(project)
    damping.require_damping(profile, "demo")
    with pytest.raises(AdapterError, match="paired device"):
        damping.require_damping(profile, "other")

    doc["lifecycle"]["on_stop"][0]["kd"] = .8
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(AuthorityError, match="changed since approval"):
        damping._finish_hil(project, "demo", profile.lifecycle.damping_profile_sha256)


@pytest.mark.parametrize("defect", [None, "extra", "missing", "named", "writer", "qos", "type", "ros1"])
def test_bare_command_graph_and_receiver_checks(duplex, defect):
    graph = Graph()
    graph.publishers[TOPIC] = [peer(MARK, TYPE, node_namespace=MARK)]
    kind = "example_msgs/msg/JointCommand"
    receiver = peer(MARK, kind, "RELIABLE", MARK)
    graph.subscribers = [receiver]
    if defect == "extra":
        graph.subscribers.append(peer("recorder", kind))
    elif defect == "missing":
        graph.subscribers.clear()
    elif defect == "named":
        receiver.node_name = "driver"
    elif defect == "writer":
        graph.publishers["/bench/targets"] = [peer("vendor", kind)]
    elif defect == "qos":
        receiver.qos_profile.reliability.name = "BEST_EFFORT"
    elif defect == "type":
        receiver.topic_type = TYPE
    elif defect == "ros1":
        receiver.ros_version = 1
    report = describe(require_output(duplex, "demo"))
    inspect_graph(graph, report)
    ep = next(e for e in report["endpoints"] if e["direction"] == "write")
    assert ep["node"] is None and ep["source"] == "bare_dds"
    assert bool(report["differences"]) == bool(defect)
    if defect in (None, "writer"):
        assert _match(ep, graph.subscribers)["reliability"] == "reliable"
    else:
        with pytest.raises(AdapterError):
            _match(ep, graph.subscribers)


@pytest.fixture
def driver(ros, api, monkeypatch):
    monkeypatch.setattr(ros_port, "open_node", native.open_node)
    monkeypatch.setattr(RosPort, "_spin", lambda self: None)
    gids = {TOPIC: bytes(range(24))}

    def graph(handle, topic, publishers):
        if topic == "/bench/imu":
            return [("driver", "/bench", "sensor_msgs/msg/Imu", 2, 2, 1)]
        if topic == "/bench/targets":
            if publishers or topic not in gids:
                return []
            return [(MARK, MARK, "example_msgs/msg/JointCommand", 1, 2, 0, gids[topic])]
        assert publishers and topic == TOPIC
        return [(MARK, MARK, TYPE, 2, 2, 0, gids[topic])]

    api.graph.side_effect = graph
    api.nodes.return_value = []
    api.endpoint.side_effect = range(5)
    api.count.return_value = 1
    return gids


def test_only_bind_receiver_after_driver_starts(duplex, driver, api):
    out = "/bench/targets"
    with RosPort(duplex, "demo") as monitor:
        assert set(monitor.dds_peers) == {TOPIC}

    # A new sender discovers its own input, without reusing the monitor's ID.
    driver[TOPIC] = bytes(range(1, 25))
    with RosPort(duplex, "demo", output=True) as port:
        node = port._node
        api.bind_dds_reader.assert_called_with(node.handle, port._subscriptions["joint_state"], driver[TOPIC].hex())
        assert all(call.args[1] != out for call in api.graph.call_args_list)
        assert set(port.dds_peers) == {TOPIC}

        def start(command, timeout):
            assert command == ("up", "driver")
            driver[out] = bytes(range(16, 40))
            return Mock(returncode=0)

        authority.acquire(port.manifest.lifecycle, start)
        port._sample = Mock(return_value=(None, {}, None))
        port.inspect_health()
        assert port.dds_peers[out]["gid"] == driver[out].hex()
        for ep in port.endpoints.values():
            if ep.get("source"):
                name = ep["name"]
                peers = node.get_publishers_info_by_topic if name == TOPIC else node.get_subscriptions_info_by_topic
                _match(ep, peers(name))
                driver[name] = bytes(reversed(driver[name]))
                with pytest.raises(AdapterError, match="changed"):
                    _match(ep, peers(name))
        assert "_binding" not in str(duplex.document)
        api.publish.assert_not_called()


@pytest.mark.parametrize("gid", [None, bytes(16), bytes(15), bytes(16) + bytes(range(8))])
def test_missing_or_invalid_native_identity_blocks_output(duplex, driver, api, gid):
    with RosPort(duplex, "demo", output=True) as port:
        driver["/bench/targets"] = gid
        with pytest.raises(AdapterError, match="identity"):
            port.inspect_health()
        assert set(port.dds_peers) == {TOPIC}
        assert not any(call.args[1] for call in api.endpoint.call_args_list)
        api.publish.assert_not_called()
