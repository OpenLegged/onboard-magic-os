"""Exercise the ROS 1 XML-RPC and TCPROS discovery path without a ROS install."""

import sys
import threading
import time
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
    calls, probes, transports = [], [], []

    def request(transport, host, handler, body, verbose):
        args, method = loads(body)
        if method in ("getPublications", "getSubscriptions"):
            assert host == "driver:1234"
        else:
            assert host == "master:11311"
        calls.append((method, *args))
        if method == "system.multicall":
            transports.append(transport)
            if "wait" in responses:
                responses["wait"]()
            results = []
            for call in args[0]:
                kind = call["methodName"]
                assert kind in ("getSystemState", "lookupNode")
                value = responses[kind]
                if kind == "lookupNode":
                    value = responses.get((kind, call["params"][1]), value)
                if isinstance(value, Exception):
                    raise value
                results.append([[-1, "unknown node", ""] if value is None else [1, "ok", value]])
            return (results,)
        result = responses[method]
        if isinstance(result, Exception):
            raise result
        return ([1, "ok", result],)

    def connect(address, timeout):
        assert address == ("driver", 5678) and 0 < timeout <= 1
        return nullcontext(object())

    monkeypatch.setenv("ROS_MASTER_URI", "http://master:11311/")
    monkeypatch.setattr(ros1_graph._Transport, "request", request)
    monkeypatch.setattr(ros1_graph._GraphWatch, "_period", .01)
    monkeypatch.setattr(ros1_graph, "socket", SimpleNamespace(create_connection=connect))
    monkeypatch.setitem(sys.modules, "rosgraph.network", SimpleNamespace(
        write_ros_handshake_header=lambda stream, data: probes.append(data),
        read_ros_handshake_header=lambda *_: header,
    ))
    node = ros1_graph.Ros1Graph(SimpleNamespace(get_name=lambda: "/omo"))
    yield SimpleNamespace(node=node, state=state, responses=responses, calls=calls, probes=probes,
                          header=header, transports=transports)
    node.close_graph()


def test_device_probe_discovers_ros1_subscriber_only_topics_and_fields(server, monkeypatch):
    from omo.real import probe

    monkeypatch.setattr(probe, "ros_version", lambda: 1)
    monkeypatch.setattr(probe, "require_ros", lambda: object())
    report = probe.probe({"action": "graph"}, "demo", 1)
    assert report["nodes"] == ["/bench/driver"]
    targets = next(row for row in report["topics"] if row["topic"] == "/bench/targets")
    assert targets["publishers"] == []
    assert targets["subscribers"] == [{
        "node": "/bench/driver", "type": "example_msgs/msg/JointCommand",
        "depth": None, "reliability": None, "durability": None,
    }]
    types = {
        "example_msgs/msg/JointCommand": SimpleNamespace(__slots__=["joints"], _slot_types=["vendor/Row[]"]),
        "vendor/msg/Row": SimpleNamespace(__slots__=["q"], _slot_types=["float64"]),
    }
    monkeypatch.setattr(probe, "message_types", lambda ros1: (types.__getitem__, None) if ros1 else None)
    result = probe.probe({"action": "schema", "topic": "/bench/targets",
                          "type": "example_msgs/msg/JointCommand"}, "demo", 1)
    assert result["layouts"]["vendor/msg/Row"] == {"q": "float64"}
    assert not server.probes
    assert {call[0] for call in server.calls} == {
        "getSystemState", "lookupNode", "getSubscriptions", "getPublications",
    }


def test_same_manifest_inspects_ros1_peers_without_a_command_writer(server):
    ros1_graph.check_master()
    report = describe(load_manifest(EXAMPLE))
    inspect_graph(server.node, report)
    assert report["graph_checked"] and not report["differences"] and not report["output_enabled"]
    endpoints = {ep["role"]: ep for ep in report["endpoints"]}
    assert endpoints["outputs.motors"]["writers"] == []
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


def _bind(server):
    inputs = {"joint_state": {"name": "/bench/joints", "node": "/bench/driver"}}
    command = {"name": "/bench/targets", "node": "/bench/driver"}
    server.state[1].append(["/bench/joints", ["/omo"]])
    server.node.get_publishers_info_by_topic("/bench/joints")
    server.state[0].append(["/bench/targets", ["/omo"]])
    return inputs, command


@pytest.mark.parametrize("fault, message", [
    ("source", "source"), ("subscription", "lost ROS 1 subscription"),
    ("driver", "exclusive"), ("writer", "exclusive"),
    ("identity", "identity changed"), ("unregistered", "unknown node"),
])
def test_watcher_revokes_on_graph_change_and_stays_revoked(server, fault, message):
    inputs, command = _bind(server)
    # The extra recorder neither replaces the driver nor invalidates the graph.
    server.state[1][0][1].append("/recorder")
    revoked = threading.Event()
    watch = server.node.watch(inputs, command, on_error=revoked.set)
    try:
        watch.check()
        assert server.transports
        if fault == "source":
            server.state[0][0][1].append("/unexpected")
        elif fault == "subscription":
            server.state[1][-1][1].clear()
        elif fault == "driver":
            server.state[1][0][1].remove("/bench/driver")
        elif fault == "writer":
            server.state[0][-1][1].append("/other")
        elif fault == "identity":
            server.responses["lookupNode", "/bench/driver"] = "http://replacement:1234/"
        else:
            server.responses["lookupNode", "/bench/driver"] = None
        assert revoked.wait(1)
        for _ in range(2):
            with pytest.raises(AuthorityError, match=message):
                watch.check()
    finally:
        watch.close()


def test_watcher_rejects_competition_on_any_command_topic(server):
    inputs, command = _bind(server)
    other = {"name": "/bench/second", "node": "/bench/aux"}
    server.state[0].append([other["name"], ["/omo"]])
    server.state[1].append([other["name"], [other["node"]]])
    revoked = threading.Event()
    watch = server.node.watch(inputs, [command, other], on_error=revoked.set)
    try:
        watch.check()
        server.state[0][-1][1].append("/other")
        assert revoked.wait(1)
        with pytest.raises(AuthorityError, match="exclusive"):
            watch.check()
    finally:
        watch.close()


def test_watcher_checks_discovered_identity_before_arming(server):
    inputs, command = _bind(server)
    server.responses["lookupNode", "/bench/driver"] = "http://replacement:1234/"
    revoked = []
    with pytest.raises(AuthorityError, match="identity changed"):
        server.node.watch(inputs, command, on_error=lambda: revoked.append(True))
    assert revoked == [True]


def test_watcher_requires_one_successful_master_check_before_arming(server):
    inputs, command = _bind(server)
    server.responses["getSystemState"] = TimeoutError("no initial snapshot")
    with pytest.raises(AdapterError, match="no initial snapshot"):
        server.node.watch(inputs, command)
    assert len(server.transports) == 1


def test_slow_initial_and_background_graph_checks_do_not_expire_the_writer(server):
    inputs, command = _bind(server)
    started, resume, checked_again = threading.Event(), threading.Event(), threading.Event()
    revoked = threading.Event()

    def hold_response():
        if len(server.transports) == 1:
            time.sleep(.12)  # Longer than the former 100 ms maximum graph age.
        elif len(server.transports) == 2:
            started.set()
            assert resume.wait(2)
        else:
            checked_again.set()

    server.responses["wait"] = hold_response
    watch = server.node.watch(inputs, command, on_error=revoked.set)
    try:
        assert started.wait(1)
        assert server.transports[0] is not server.node._graph_master("transport")
        before = len(server.calls)
        assert not revoked.wait(.12)
        for _ in range(50):
            watch.check()
        assert len(server.calls) == before
        resume.set()
        assert checked_again.wait(1)
        watch.check()
        assert not revoked.is_set()
    finally:
        resume.set()
        watch.close()


@pytest.mark.parametrize("error", [TimeoutError, ConnectionRefusedError])
def test_watcher_retries_transport_errors_then_detects_another_writer(server, error):
    inputs, command = _bind(server)
    recovered, revoked = threading.Event(), threading.Event()

    def temporary_outage():
        # Complete the initial synchronous check, fail two background RPCs,
        # and let the next one succeed before introducing a real conflict.
        if len(server.transports) in (2, 3):
            raise error("temporary Master outage")
        if len(server.transports) >= 5:
            recovered.set()

    server.responses["wait"] = temporary_outage
    watch = server.node.watch(inputs, command, on_error=revoked.set)
    try:
        assert recovered.wait(1)
        watch.check()
        assert not revoked.is_set()
        server.state[0][-1][1].append("/other")
        assert revoked.wait(1)
        with pytest.raises(AuthorityError, match="exclusive"):
            watch.check()
    finally:
        watch.close()


def test_close_prevents_callbacks_from_a_still_pending_query(server):
    inputs, command = _bind(server)
    started, resume = threading.Event(), threading.Event()
    notifications = []

    def hold_response():
        started.set()
        assert resume.wait(2)

    watch = server.node.watch(inputs, command, on_error=lambda: notifications.append(None))
    try:
        server.responses["wait"] = hold_response
        assert started.wait(1)
        server.state[0][-1][1].append("/other")
        watch.close()
        assert watch._thread.is_alive()  # The blocked RPC did not delay close().
        with pytest.raises(AuthorityError, match="closed"):
            watch.check()
    finally:
        resume.set()
        watch.close()
    watch._thread.join(1)
    assert not watch._thread.is_alive() and not notifications
