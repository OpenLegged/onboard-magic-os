"""Read-only ROS topic queries through the management protocol and both ROS versions."""
from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace
from xmlrpc.client import loads

import pytest

from omo._errors import AdapterError, OmoError
from omo.ros import ros1_graph, topics
from tests.omo.conftest import hide_ros
from tests.omo.test_manage import Managed

GOLDEN = json.loads((Path(__file__).parents[1] / "fixtures/omo-ros-topics.json").read_text(encoding="utf-8"))


class FakeNode:
    def __init__(self, rows):
        self.rows = rows
        self.destroyed = False

    def get_topic_names_and_types(self):
        if isinstance(self.rows, Exception):
            raise self.rows
        return self.rows

    def destroy_node(self):
        self.destroyed = True


@pytest.fixture
def ros2(monkeypatch):
    hide_ros(monkeypatch)
    monkeypatch.setenv("ROS_DISTRO", "humble")
    node = FakeNode([
        ("/rosout", ["rcl_interfaces/msg/Log"]),
        ("/parameter_events", ["rcl_interfaces/msg/ParameterEvent"]),
    ])
    calls = []

    def create_node(name, **options):
        calls.append((name, options))
        return node

    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(
        ok=lambda: True,
        create_node=create_node,
    ))
    monkeypatch.setattr(topics, "DISCOVERY_SECONDS", 0)
    yield SimpleNamespace(node=node, calls=calls)
    assert node.destroyed


def test_ros2_topics_are_sorted_and_validated(ros2):
    result = topics.list_topics()
    assert result == {
        "ros_version": 2,
        "ros": "humble",
        "topics": [
            {"name": "/parameter_events", "types": ["rcl_interfaces/msg/ParameterEvent"]},
            {"name": "/rosout", "types": ["rcl_interfaces/msg/Log"]},
        ],
    }
    assert ros2.calls == [("omo_ros_topics", {"use_global_arguments": False})]


def test_golden_reply_matches_the_read_only_query(monkeypatch):
    assert GOLDEN["capability"] == {"ros_topics": True}
    reply = GOLDEN["ros2"]["reply"]
    hide_ros(monkeypatch)
    monkeypatch.setenv("ROS_DISTRO", reply["ros"])
    node = FakeNode([(row["name"], row["types"]) for row in reversed(reply["topics"])])
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(
        ok=lambda: True,
        create_node=lambda *args, **options: node,
    ))
    monkeypatch.setattr(topics, "DISCOVERY_SECONDS", 0)
    assert {"ok": True, **topics.list_topics()} == reply


def test_ros2_topics_merges_types_and_rejects_bad_rows(monkeypatch):
    assert topics._sorted_topics([
        ("/b", ["z/msg/Z", "a/msg/A"]),
        ("/a", ["x/msg/X"]),
    ]) == [
        {"name": "/a", "types": ["x/msg/X"]},
        {"name": "/b", "types": ["a/msg/A", "z/msg/Z"]},
    ]
    for rows in ([("relative", ["a/msg/A"])], [("/ok", "not-a-list")],
                 [("/ok", ["bad type"])], [("/ok",)]):
        with pytest.raises(AdapterError):
            topics._sorted_topics(rows)


def test_ros2_query_failure_is_loud_and_destroys_the_node(monkeypatch):
    hide_ros(monkeypatch)
    monkeypatch.setenv("ROS_DISTRO", "humble")
    node = FakeNode(RuntimeError("graph unavailable"))
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(
        ok=lambda: True,
        create_node=lambda *args, **options: node,
    ))
    monkeypatch.setattr(topics, "DISCOVERY_SECONDS", 0)
    with pytest.raises(AdapterError, match="graph unavailable"):
        topics.list_topics()
    assert node.destroyed


def test_ros2_context_not_running_is_refused(monkeypatch):
    hide_ros(monkeypatch)
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(
        ok=lambda: False,
        create_node=lambda *args, **options: pytest.fail("must not create a node"),
    ))
    with pytest.raises(OmoError, match="not initialized"):
        topics.list_topics()


def test_missing_ros_environment_fails_instead_of_returning_an_empty_list(monkeypatch):
    hide_ros(monkeypatch)
    for key in ("OMO_ROS_VERSION", "ROS_DISTRO", "ROS_VERSION"):
        monkeypatch.delenv(key, raising=False)
    with pytest.raises(OmoError, match="ROS 2 is not available"):
        topics.list_topics()


def test_ros1_topics_use_the_master_without_creating_publishers(monkeypatch):
    hide_ros(monkeypatch)
    monkeypatch.setenv("ROS_VERSION", "1")
    monkeypatch.setenv("ROS_DISTRO", "noetic")
    monkeypatch.setitem(sys.modules, "rospy", SimpleNamespace())
    master_state = [
        [["/bench/joints", ["/driver"]], ["/bench/imu", ["/driver"]]],
        [["/bench/targets", ["/driver"]], ["/bench/watched", ["/driver"]]],
        [],
    ]
    responses = {
        "getSystemState": master_state,
        "getPublishedTopics": [
            ["/bench/joints", "sensor_msgs/JointState"],
            ["/bench/targets", "example_msgs/JointCommand"],
            ["/bench/imu", "sensor_msgs/Imu"],
        ],
        "lookupNode": "http://driver:1234/",
        "getSubscriptions": [
            ["/bench/targets", "example_msgs/JointCommand"],
            ["/bench/watched", "std_msgs/String"],
        ],
    }
    calls = []

    def request(transport, host, handler, body, verbose):
        args, method = loads(body)
        calls.append((method, host))
        if method == "close":
            return ([1, "ok", None],)
        if method in ("getPublications", "getSubscriptions"):
            assert host == "driver:1234"
        else:
            assert host == "master:11311"
        result = responses[method]
        return ([1, "ok", result],)

    monkeypatch.setenv("ROS_MASTER_URI", "http://master:11311/")
    monkeypatch.setattr(ros1_graph._Transport, "request", request)
    result = topics.list_topics()
    assert result == {
        "ros_version": 1,
        "ros": "noetic",
        "topics": [
            {"name": "/bench/imu", "types": ["sensor_msgs/msg/Imu"]},
            {"name": "/bench/joints", "types": ["sensor_msgs/msg/JointState"]},
            {"name": "/bench/targets", "types": ["example_msgs/msg/JointCommand"]},
            {"name": "/bench/watched", "types": ["std_msgs/msg/String"]},
        ],
    }
    assert [call[0] for call in calls] == [
        "getSystemState", "getPublishedTopics", "lookupNode", "getSubscriptions",
    ]


def test_keeper_declares_and_answers_ros_topics(tmp_path):
    rows = [
        {"name": "/parameter_events", "types": ["rcl_interfaces/msg/ParameterEvent"]},
        {"name": "/rosout", "types": ["rcl_interfaces/msg/Log"]},
    ]
    held = Managed(tmp_path / "serve", ros_topics=lambda: {
        "ros_version": 2, "ros": "humble", "topics": rows,
    })
    held.connect()
    try:
        status = held.ask("status")
        assert status["ok"] is True
        assert status["capabilities"]["ros_topics"] is True
        reply = held.ask("ros.topics")
        assert reply["ok"] is True
        assert reply["ros_version"] == 2 and reply["ros"] == "humble"
        assert reply["topics"] == rows
    finally:
        held.close()


def test_keeper_reports_ros_topic_failure_instead_of_empty_success(tmp_path):
    def fail():
        raise AdapterError("ROS 2 topic query failed: graph unavailable")

    held = Managed(tmp_path / "serve", ros_topics=fail)
    held.connect()
    try:
        reply = held.ask("ros.topics")
        assert reply["ok"] is False
        assert "graph unavailable" in reply["error"]
    finally:
        held.close()


def test_keeper_default_ros_topics_fails_without_ros(tmp_path, monkeypatch):
    hide_ros(monkeypatch)
    for key in ("OMO_ROS_VERSION", "ROS_DISTRO", "ROS_VERSION"):
        monkeypatch.delenv(key, raising=False)
    held = Managed(tmp_path / "serve")
    held.connect()
    try:
        reply = held.ask("ros.topics")
        assert reply["ok"] is False
        assert "ROS 2 is not available" in reply["error"]
    finally:
        held.close()
