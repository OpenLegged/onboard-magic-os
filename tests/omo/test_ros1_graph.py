"""Exercise the ROS 1 XML-RPC and TCPROS discovery path without a ROS install."""

import sys
from contextlib import nullcontext
from types import SimpleNamespace
from xmlrpc.client import loads

import pytest

from omo._errors import AdapterError, AuthorityError
from omo.adapter import load_manifest
from omo.real.graph import _describe_peer, describe, inspect_graph
from omo.real.ros_port import _match
from omo.ros import ros1_graph
from tests.omo.conftest import EXAMPLE


@pytest.fixture
def server(monkeypatch):
    driver = "/bench/driver"
    state = [
        [["/bench/joints", [driver]], ["/bench/imu", [driver]]],
        [["/bench/targets", [driver]]],
        [["/bench/status", [driver]], ["/bench/unrelated", [driver]]],
    ]
    responses = {
        "getPid": 123,
        "getSystemState": state,
        "lookupNode": "http://driver:1234/",
        "getPublications": [["/bench/joints", "sensor_msgs/JointState"], ["/bench/imu", "sensor_msgs/Imu"]],
        "getSubscriptions": [["/bench/targets", "example_msgs/JointCommand"]],
        "lookupService": "rosrpc://driver:5678",
    }
    header = {"callerid": driver, "type": "std_srvs/Trigger"}
    calls, probes = [], []

    def request(transport, host, handler, body, verbose):
        args, method = loads(body)
        if method in ("getPublications", "getSubscriptions"):
            assert host == "driver:1234"
        else:
            assert host == "master:11311"
        calls.append((method, *args))
        result = responses[method]
        if isinstance(result, Exception):
            raise result
        return ([1, "ok", result],)

    def connect(address, timeout):
        assert address == ("driver", 5678) and 0 < timeout <= 1
        return nullcontext(object())

    monkeypatch.setenv("ROS_MASTER_URI", "http://master:11311/")
    monkeypatch.setattr(ros1_graph._Transport, "request", request)
    monkeypatch.setattr(ros1_graph, "socket", SimpleNamespace(create_connection=connect))
    monkeypatch.setitem(sys.modules, "rosgraph.network", SimpleNamespace(
        write_ros_handshake_header=lambda stream, data: probes.append(data),
        read_ros_handshake_header=lambda *_: header,
    ))
    node = ros1_graph.Ros1Graph(SimpleNamespace(get_name=lambda: "/omo"))
    yield SimpleNamespace(node=node, state=state, responses=responses, calls=calls, probes=probes, header=header)
    node.close_graph()


def test_same_manifest_inspects_ros1_peers_without_a_command_writer(server):
    ros1_graph.check_master()
    report = describe(load_manifest(EXAMPLE))
    inspect_graph(server.node, report)
    assert report["graph_checked"] and not report["differences"] and not report["output_enabled"]
    endpoints = {ep["role"]: ep for ep in report["endpoints"]}
    assert endpoints["joint_command"]["writers"] == []
    assert endpoints["joint_state"]["observed"] == [{
        "node": "/bench/driver", "type": "sensor_msgs/msg/JointState",
        "reliability": None, "durability": None, "depth": None,
    }]
    assert endpoints["services.status"]["observed"] == [
        {"node": "/bench/driver", "type": "std_srvs/srv/Trigger"}
    ]
    # Both sensors and the command sink share one node. Each direction
    # requires only one RPC and no other service should have been probed.
    assert [call[0] for call in server.calls] == [
        "getPid", "getSystemState", "lookupNode", "getPublications", "getSubscriptions", "lookupService",
    ]
    assert server.probes == [{
        "probe": "1", "callerid": "/omo", "service": "/bench/status", "md5sum": "*",
    }]


def test_ros1_graph_refresh_detects_changed_types_and_another_writer(server):
    node = server.node
    assert node.get_subscriptions_info_by_topic("/bench/targets")[0].topic_type == "example_msgs/msg/JointCommand"
    server.responses["getSubscriptions"][0][1] = "other/Command"
    server.state[0].append(["/bench/targets", ["/other"]])
    server.responses["getPublications"].append(["/bench/targets", "example_msgs/JointCommand"])
    server.header["type"] = "other/Status"
    report = describe(load_manifest(EXAMPLE))
    inspect_graph(node, report)
    issues = " ".join(report["differences"])
    assert "existing writer(s): /other" in issues
    assert "other/msg/Command" in issues and "other/srv/Status" in issues


def test_service_probe_must_match_the_master(server):
    server.header["callerid"] = "/other"
    with pytest.raises(AdapterError, match="provider changed"):
        server.node.service_providers("/bench/status")
    server.state[2][0][1].append("/other")
    server.node.refresh_graph()
    with pytest.raises(AdapterError, match="Ambiguous"):
        server.node.service_providers("/bench/status")
    assert server.node.service_providers("/missing") == []


def test_stop_service_requires_the_actual_generated_definition(server):
    server.header["md5sum"] = "expected"
    assert server.node.service_providers("/bench/status", md5sum="expected") == [
        ("/bench/driver", "std_srvs/srv/Trigger"),
    ]
    server.header["md5sum"] = "different"
    with pytest.raises(AdapterError, match="definition differs"):
        server.node.service_providers("/bench/status", md5sum="expected")


def test_stream_requires_one_source_and_one_writer_even_with_a_recorder(server):
    node = server.node
    driver = "/bench/driver"
    topic = "/bench/targets"
    writers = ["/omo"]
    server.state[0].append([topic, writers])
    receivers = server.state[1][0][1]
    receivers.append("/recorder")
    node.refresh_graph()
    node.check_input("/bench/joints", driver)
    node.check_writer(topic, driver)

    server.state[0][0][1].append("/other")
    writers.append("/other")
    node.refresh_graph()
    with pytest.raises(AdapterError, match="source"):
        node.check_input("/bench/joints", driver)
    with pytest.raises(AuthorityError):
        node.check_writer(topic, driver)

    writers.remove("/other")
    receivers.remove(driver)
    node.refresh_graph()
    with pytest.raises(AuthorityError):
        node.check_writer(topic, driver)


def test_stale_registration_and_graph_failure_cannot_reuse_a_previous_snapshot(server):
    node = server.node
    assert node.get_publishers_info_by_topic("/bench/joints")
    server.responses["getPublications"] = []
    node.refresh_graph()
    with pytest.raises(AdapterError, match="no longer reports"):
        node.get_publishers_info_by_topic("/bench/joints")
    server.responses["getSystemState"] = TimeoutError("timeout")
    with pytest.raises(AdapterError, match="getSystemState"):
        node.refresh_graph()
    with pytest.raises(AdapterError, match="getSystemState"):
        node.get_publishers_info_by_topic("/bench/joints")


def test_ros1_master_unreachable_before_registration(server):
    server.responses["getPid"] = ConnectionRefusedError("unreachable")
    with pytest.raises(AdapterError, match="getPid"):
        ros1_graph.check_master(timeout=.1)


def test_missing_ros2_qos_does_not_select_ros1():
    with pytest.raises(AdapterError, match="QoS"):
        _describe_peer(SimpleNamespace(qos_profile=None))


def test_ros1_default_queue_does_not_relax_identity_or_type(server):
    endpoint = {"name": "/bench/joints", "node": "/bench/driver", "direction": "read",
                "type": "sensor_msgs/msg/JointState", "qos": None}
    peers = server.node.get_publishers_info_by_topic(endpoint["name"])
    assert _match(endpoint, peers) == {"depth": 1}
    with pytest.raises(AdapterError, match="node differs"):
        _match({**endpoint, "node": "/other"}, peers)
    with pytest.raises(AdapterError, match="type differs"):
        _match({**endpoint, "type": "other/msg/State"}, peers)
    with pytest.raises(AdapterError, match="exactly one"):
        _match(endpoint, peers + peers)
