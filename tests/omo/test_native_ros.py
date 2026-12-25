"""The Python host above a simulated native topic transport. No ROS needed."""
import sys
from enum import IntEnum
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from omo._errors import AdapterError
from omo.adapter import load_manifest
from omo.bus import COMMAND, STATE
from omo.real import ros_port
from omo.ros import native
from omo.ros.bus import RosBus
from tests.omo.conftest import EXAMPLE
from tests.omo.test_ros_port import ros as ros


class Reliability(IntEnum):
    RELIABLE = 1
    BEST_EFFORT = 2


class Durability(IntEnum):
    TRANSIENT_LOCAL = 1
    VOLATILE = 2


class FoxyReliability(IntEnum):
    RMW_QOS_POLICY_RELIABILITY_RELIABLE = 1
    RELIABLE = RMW_QOS_POLICY_RELIABILITY_RELIABLE
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT = 2
    BEST_EFFORT = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT
    SYSTEM_DEFAULT = 0


class FoxyDurability(IntEnum):
    RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL = 1
    TRANSIENT_LOCAL = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL
    RMW_QOS_POLICY_DURABILITY_VOLATILE = 2
    VOLATILE = RMW_QOS_POLICY_DURABILITY_VOLATILE
    UNKNOWN = 3


@pytest.fixture
def api(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(
        QoSProfile=SimpleNamespace, ReliabilityPolicy=Reliability, DurabilityPolicy=Durability,
        HistoryPolicy=SimpleNamespace(KEEP_LAST=1),
    ))
    module = Mock()
    module.open_node.return_value = object()
    monkeypatch.setattr(native, "import_module", lambda name: module)
    return module


@pytest.mark.parametrize("policies", [(FoxyReliability, FoxyDurability), (Reliability, Durability)])
@pytest.mark.parametrize("reliability,reliable", [("reliable", True), ("best_effort", False)])
@pytest.mark.parametrize("durability,transient", [("transient_local", True), ("volatile", False)])
def test_native_endpoints_preserve_qos(api, policies, reliability, reliable, durability, transient):
    qos_module = sys.modules["rclpy.qos"]
    qos_module.ReliabilityPolicy, qos_module.DurabilityPolicy = policies
    qos = ros_port.ros_qos(dict(reliability=reliability, durability=durability, depth=3))
    node = native.open_node("test")
    kind = "std_msgs/msg/String"
    node.create_publisher(kind, "/out", qos)
    node.create_subscription(kind, "/in", None, qos)
    assert [call.args for call in api.endpoint.call_args_list] == [
        (node.handle, True, kind, "/out", 3, reliable, transient),
        (node.handle, False, kind, "/in", 3, reliable, transient),
    ]
    node.destroy_node()


@pytest.mark.parametrize("reliability,durability", [("system_default", "volatile"), ("reliable", "unknown")])
def test_native_endpoint_rejects_unsupported_qos(api, reliability, durability):
    qos_module = sys.modules["rclpy.qos"]
    qos_module.ReliabilityPolicy, qos_module.DurabilityPolicy = FoxyReliability, FoxyDurability
    qos = ros_port.ros_qos(dict(reliability=reliability, durability=durability, depth=1))
    node = native.open_node("test")
    with pytest.raises(AdapterError, match="QoS"):
        node.create_publisher("std_msgs/msg/String", "/out", qos)
    api.endpoint.assert_not_called()
    node.destroy_node()


def test_native_hil_uses_generic_messages_and_reliable_lockstep(api):
    api.endpoint.side_effect = [3, 7]
    node = native.simulation_node("omo_web_sim", "/fake")
    api.open_node.assert_called_once_with("omo_web_sim", "/fake", True)
    bus = RosBus(node, "/fake", publish=(STATE,), lockstep_timeout=1.)
    received = []
    bus.subscribe(COMMAND, received.append)
    assert [args.args[1:] for args in api.endpoint.call_args_list] == [
        (True, "std_msgs/msg/String", bus.name(STATE), 1, True, True),
        (False, "std_msgs/msg/String", bus.name(COMMAND), 1, True, False),
    ]
    bus.publish(STATE, "initial")
    api.prepare.assert_called_once_with(node.handle, 3, {"data": "initial"})
    api.publish.assert_called_once_with(node.handle, 3, api.prepare.return_value)
    api.poll.return_value = 7
    api.latest.return_value = (12., 30, {"data": "command"}, 1)
    bus.spin(.2)
    assert received == ["command"]
    bus.dispose()
    node.destroy_node()
    assert node.handle is None and not node.callbacks


def test_broken_ros_binary_does_not_silently_start_another_backend(monkeypatch):
    load = Mock(side_effect=ModuleNotFoundError("dependency", name="unavailable_dependency"))
    monkeypatch.setattr(native, "import_module", load)
    with pytest.raises(ModuleNotFoundError, match="dependency"):
        native.open_node("node")


def test_native_writer_failed_encode_never_publishes(api):
    api.endpoint.return_value = 1
    api.prepare.side_effect = ValueError("wrong field")
    node = native.open_node("test")
    pub = node.create_publisher("std_msgs/msg/String", "/synthetic",
                                ros_port.ros_qos(dict(reliability="reliable", durability="volatile", depth=1)))
    with pytest.raises(AdapterError, match="wrong field"):
        pub.prepare({"bad": 0})
    api.publish.assert_not_called()
    assert node.destroy_publisher(pub)
    api.remove_writer.assert_called_once_with(node.handle, 1)
    node.destroy_node()


def test_service_discovery_uses_one_graph_even_without_stop_rpc(api, monkeypatch):
    graph = Mock()
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(create_node=lambda *a, **kw: graph))
    node = native.open_node("reader")
    node.enable_services()
    assert node.get_node_names_and_namespaces() is graph.get_node_names_and_namespaces.return_value
    assert node.get_service_names_and_types_by_node("driver", "/") is graph.get_service_names_and_types_by_node.return_value
    api.nodes.assert_not_called()
    node.destroy_node()
    graph.destroy_node.assert_called_once()


def test_monitor_can_skip_missing_imu_support_and_damping_only_decodes_joints(ros, api):
    profile = load_manifest(EXAMPLE)
    node = native.open_node("reader")
    port = ros_port.RosPort(profile, "demo")
    port._node = node
    port._transport = ros_port.RosEndpoints(node)
    types = {topic: peers[0].topic_type for topic, peers in ros.publishers.items() if peers}
    api.graph.side_effect = lambda h, t, p: [("driver", "/bench", types[t], 2, 2, 1)]
    api.endpoint.side_effect = [0, RuntimeError("missing type")]
    port._subscribe(None)
    assert list(port._inputs) == ["joint_state"]
    assert any("imu: missing type" in s for s in port.warnings)
    port._subscriptions["imu"] = 1
    api.latest.return_value = (1., 2, {}, 3)
    assert port._entries(joints_only=True) == {"joint_state": api.latest.return_value}
    api.latest.assert_called_once_with(node.handle, 0)
    node.destroy_node()
