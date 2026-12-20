"""ROS 1 runtime selection, isolation and HIL lifetime without a ROS install."""

import os
import sys
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from omo import manage
from omo._cli import main
from omo._errors import AdapterError, AuthorityError, OmoError
from omo.ros import ros1, ros1_native, runtime, serve
from omo.ros.managed import RosSimulation
from tests.omo.conftest import hide_ros
from tests.omo.test_local import Browser


@pytest.fixture
def rospy(monkeypatch):
    hide_ros(monkeypatch)
    for key in ("ROS_DISTRO", "ROS_MASTER_URI"):
        monkeypatch.delenv(key, raising=False)
    ros = SimpleNamespace(
        core=SimpleNamespace(is_initialized=lambda: ros.init_node.called),
        init_node=Mock(), is_shutdown=lambda: False, signal_shutdown=Mock(),
        Publisher=Mock(), Subscriber=Mock(), get_name=lambda: "/test",
    )
    monkeypatch.setitem(sys.modules, "rospy", ros)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=lambda **kw: SimpleNamespace(**kw)))
    monkeypatch.setattr(ros1, "check_master", Mock())
    return ros


def test_version_selection_does_not_mask_explicit_or_broken_installations(rospy, monkeypatch):
    assert runtime.require_ros() is rospy
    assert runtime.ros_version() == 1
    ros2 = object()
    monkeypatch.setitem(sys.modules, "rclpy", ros2)
    assert runtime.require_ros() is ros2
    assert runtime.ros_version() == 2
    monkeypatch.setenv("ROS_VERSION", "1")
    assert runtime.require_ros() is rospy
    monkeypatch.setenv("OMO_ROS_VERSION", "2")
    assert runtime.require_ros() is ros2
    monkeypatch.setitem(sys.modules, "rclpy", None)
    with pytest.raises(OmoError, match="ROS 2 is not available"):
        runtime.require_ros()
    monkeypatch.setenv("OMO_ROS_VERSION", "10")
    with pytest.raises(OmoError, match="OMO_ROS_VERSION"):
        runtime.ros_version()
    monkeypatch.delenv("OMO_ROS_VERSION")
    monkeypatch.delenv("ROS_VERSION")
    missing = ModuleNotFoundError("bad ROS 2 build", name="rclpy._rclpy")
    monkeypatch.setattr(runtime, "import_module", Mock(side_effect=missing))
    with pytest.raises(OmoError, match="installed ROS 2"):
        runtime.require_ros()


def test_native_selection_only_falls_back_for_absent_extension(rospy, monkeypatch):
    load = Mock(side_effect=ModuleNotFoundError(name="omo._ros1_native"))
    monkeypatch.setattr(ros1_native, "import_module", load)
    with runtime.ros_node("sim", managed_namespace="/paired") as node:
        assert isinstance(node, ros1.Ros1Node)
    load.assert_called_once_with("omo._ros1_native")
    load.side_effect = ModuleNotFoundError("missing dependency", name="dependency")
    with pytest.raises(ModuleNotFoundError, match="missing dependency"):
        ros1_native.open_ros1_node("sim")
    load.side_effect = ImportError("incompatible ABI")
    with pytest.raises(ImportError, match="incompatible ABI"):
        ros1_native.open_ros1_node("sim")
    rospy.init_node.assert_called_once()


def test_native_graph_change_revokes_all_bound_writers(rospy, monkeypatch):
    api = Mock()
    api.name.return_value = "/bench/sim_42"
    api.endpoint.return_value = 7
    monkeypatch.setattr(ros1_native, "check_master", Mock())
    monkeypatch.setattr(ros1_native, "import_module", Mock(return_value=api))
    monkeypatch.setattr(ros1_native, "message_schema", Mock(return_value="schema"))
    with runtime.ros_node("sim", managed_namespace="/paired") as node:
        assert node.get_fully_qualified_name() == node._graph_caller == "/bench/sim_42"
        pub = node.create_publisher(object, "/targets", {"depth": 1, "durability": "volatile"})
        api.endpoint.assert_called_once_with(node.handle, True, "schema", "/targets", 1, False)
        node.bind_writer(pub, "/driver")
        api.bind_writer.assert_called_once_with(node.handle, 7, "/driver")
        node.watch = Mock()
        node.watch_output({}, [{}, {}], [pub, SimpleNamespace(index=8)])
        callbacks = node.watch.call_args.kwargs
        assert set(callbacks) == {"on_error"}
        api.revoke_writer.assert_not_called()
        callbacks["on_error"]()
        assert api.revoke_writer.call_args_list == [call(node.handle, 7), call(node.handle, 8)]
    rospy.init_node.assert_not_called()


def test_managed_gateway_is_lazy_isolated_and_reuses_rospy(rospy, monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_HOSTNAME", "device.local")
    monkeypatch.setenv("ROS_IP", "192.0.2.3")
    monkeypatch.setenv("ROS_MASTER_URI", "http://localhost:12345")
    monkeypatch.setenv("ROS_DISTRO", "noetic")

    def gateway(bus, wire, root, *, managed_ros, namespace, timeout, ros, **options):
        assert not rospy.init_node.called
        assert managed_ros and ros == "noetic" and options["ros_version"] == 1
        assert os.environ["ROS_IP"] == "127.0.0.1" and "ROS_HOSTNAME" not in os.environ
        device = manage._host_environment()
        assert (device["ROS_HOSTNAME"], device["ROS_IP"]) == ("device.local", "192.0.2.3")
        runtime.configure_managed_host(device)
        assert device["ROS_IP"] == "127.0.0.1" and "ROS_HOSTNAME" not in device
        assert device["ROS_MASTER_URI"] == "http://localhost:12345"
        page = Browser()
        simulation = RosSimulation(page, namespace, timeout)
        runs = set()
        for _ in range(2):
            page.handshake()
            with simulation.attach(page.connection) as run:
                runs.add(run)
            simulation.disconnect()
            page.connection += 1
        assert len(runs) == 2
        rospy.init_node.assert_called_once()
        assert rospy.init_node.call_args.kwargs["disable_signals"]
        assert not rospy.signal_shutdown.called
        assert rospy.Publisher.return_value.unregister.call_count == 8
        assert rospy.Subscriber.return_value.unregister.call_count == 6
        latches = {args[0].split("/")[-1]: kw["latch"] for args, kw in rospy.Publisher.call_args_list}
        assert latches == {"info": True, "state": True, "receipt": False, "restart": False}
        return 0

    monkeypatch.setattr(serve, "_run_service", gateway)
    assert main(["serve", "--device", "test", "--root", str(tmp_path)]) == 0
    rospy.signal_shutdown.assert_called_once()
    assert (os.environ["ROS_HOSTNAME"], os.environ["ROS_IP"]) == ("device.local", "192.0.2.3")


@pytest.mark.parametrize("master", ["http://controller:11311", "http://localhost:invalid", "https://localhost:11311"])
def test_managed_hil_refuses_nonlocal_master_before_init(rospy, monkeypatch, master):
    monkeypatch.setenv("ROS_MASTER_URI", master)
    with pytest.raises(OmoError, match="loopback ROS_MASTER_URI"), runtime.ros_node(
        "sim", managed_namespace="/paired",
    ):
        pytest.fail("unexpected node")
    rospy.init_node.assert_not_called()


def test_standalone_ros_host_preserves_network_and_fails_on_missing_peer(rospy, monkeypatch, capsys):
    monkeypatch.setenv("ROS_MASTER_URI", "http://controller:12345")
    monkeypatch.setenv("ROS_HOSTNAME", "device.local")
    assert main(["ros", "host", "unused", "--timeout", "0.01"]) == 1
    assert "no description and first state" in capsys.readouterr().err
    assert os.environ["ROS_HOSTNAME"] == "device.local"
    rospy.init_node.assert_called_once()
    rospy.signal_shutdown.assert_called_once()


def test_recorder_connection_cannot_satisfy_a_bound_command_channel(rospy):
    with runtime.ros_node("live") as node:
        pub = node.create_publisher(object, "/targets", {"depth": 1, "durability": "volatile"})
        wire = rospy.Publisher.return_value
        receivers = {"/recorder"}
        wire.get_num_connections.return_value = 1
        wire.impl.has_connection.side_effect = receivers.__contains__
        assert pub.get_subscription_count() == 1
        pub.receiver = "/driver"
        assert not pub.get_subscription_count()
        receivers.add("/driver")
        assert pub.get_subscription_count()
        node.watch = Mock()
        watch = node.watch_output({}, [{}], [pub])
        watch.check.side_effect = AuthorityError("writer changed during encode")
        with pytest.raises(AuthorityError, match="writer changed during encode"):
            pub.publish("stale")
        watch.check.side_effect = None
        receivers.remove("/driver")
        assert not pub.get_subscription_count()
        with pytest.raises(AuthorityError, match="disconnected"):
            pub.publish("no driver")
        wire.publish.assert_not_called()
        assert node.destroy_publisher(pub)
    wire.unregister.assert_called_once()


def test_queue_keeps_latest_sample_and_original_receive_times(rospy, monkeypatch):
    clock = Mock(return_value=10.)
    monkeypatch.setattr(ros1, "time", SimpleNamespace(monotonic=clock))
    rospy.Time = SimpleNamespace(now=lambda: SimpleNamespace(to_nsec=lambda: int(clock() * 1e9)))
    received = []
    with runtime.ros_node("live") as node:
        for topic in ("/joints", "/imu"):
            node.create_subscription(object, topic, lambda msg: received.append((msg, node.received)), {"depth": 1})
        joints, imu = (args[2] for args, _ in rospy.Subscriber.call_args_list)
        joints("old")
        clock.return_value = 11.
        imu("imu")
        clock.return_value = 12.
        joints("latest")
        clock.return_value = 20.
        assert received == []
        assert node.spin_once(timeout_sec=0)
        assert node.spin_once(timeout_sec=0)
        assert not node.spin_once(timeout_sec=0)
        assert received == [("imu", (11., 11_000_000_000)), ("latest", (12., 12_000_000_000))]
    joints("late")
    assert not node.ok()


@pytest.mark.parametrize("field,value", [
    ("callerid", "/unrelated"), ("type", "other/State"), ("md5sum", "other"), ("latching", "1"),
])
def test_input_must_match_discovered_tcpros_connection(rospy, field, value):
    endpoint = {"node": "/driver", "name": "/state", "type": "bench/msg/State", "qos": {"durability": "volatile"}}
    header = {"callerid": "/driver", "type": "bench/State", "md5sum": "expected", "latching": "0"}
    message = SimpleNamespace(_connection_header=header, _md5sum="expected")
    with runtime.ros_node("live") as node:
        node.received = (1., 2)
        assert node.reception(message, endpoint) == (1., 2)
        header[field] = value
        with pytest.raises(AdapterError, match="/state"):
            node.reception(message, endpoint)
