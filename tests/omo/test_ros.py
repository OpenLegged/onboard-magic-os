"""The ROS 2 shell's ROS-free part: it imports without ROS 2, says what to do
when ROS 2 is missing, and names its topics and how each one travels. The
nodes themselves can only run where ROS 2 is."""
import importlib
import sys

import pytest

from omo._errors import OmoError
from omo.bus import TOPICS
from omo.ros.bus import POLICY, require_ros, topic_name


def test_the_shell_imports_without_ros_2(monkeypatch):
    for name in ("omo.ros.sim", "omo.ros.bus", "omo.ros"):
        monkeypatch.delitem(sys.modules, name, raising=False)
    monkeypatch.setitem(sys.modules, "rclpy", None)
    assert importlib.import_module("omo.ros.sim").run


def test_a_missing_ros_2_is_named_with_what_to_do(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    with pytest.raises(OmoError, match="ROS 2 is not available to this interpreter; start it from a ROS 2 shell"):
        require_ros()


def test_every_topic_has_its_policy_written_down():
    assert set(POLICY) == set(TOPICS)


@pytest.mark.parametrize(
    ("namespace", "name"),
    [("/omo", "/omo/state"), ("omo", "/omo/state"), ("/", "/state"), ("", "/state")],
)
def test_a_topic_is_a_string_under_the_namespace(namespace, name):
    assert topic_name(namespace, "state") == name


def test_only_the_description_is_kept_and_only_the_state_is_best_effort():
    assert [topic for topic, (keep, _reliable) in POLICY.items() if keep] == ["info"]
    assert [topic for topic, (_keep, reliable) in POLICY.items() if not reliable] == ["state"]
