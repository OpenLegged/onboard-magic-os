"""The ROS 2 shell's ROS-free part: it imports without ROS 2, says what to do
when ROS 2 is missing, names its topics and how each one travels — and,
against a stand-in for the two ``rclpy`` pieces it uses, what it asks of a
node. The nodes themselves can only run where ROS 2 is."""
from __future__ import annotations

import importlib
import sys
import time
import types
from collections import deque
from collections.abc import Callable

import pytest

from omo._errors import OmoError
from omo.bus import TOPICS
from omo.ros.bus import POLICY, RosBus, require_ros, topic_name


class Stub:
    def __init__(self, **names):
        self.__dict__.update(names)


class Entity:
    def __init__(self, *args):
        self.args = args


class Publisher(Entity):
    def __init__(self, *args):
        super().__init__(*args)
        self.sent: list[str] = []

    def publish(self, message):
        self.sent.append(message.data)


class Node:
    """What ``rclpy`` hands a bus; every call is kept with its arguments."""

    def __init__(self):
        self.publishers: dict[str, Publisher] = {}
        self.subscriptions: dict[str, Entity] = {}
        self.timers: list[Entity] = []

    def create_publisher(self, message_type, topic, qos):
        self.publishers[topic] = publisher = Publisher(message_type, topic, qos)
        return publisher

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscriptions[topic] = Entity(message_type, topic, callback, qos)

    def create_timer(self, period, callback):
        self.timers.append(Entity(period, callback))


@pytest.fixture
def node(monkeypatch):
    """A node, under a stand-in for ``rclpy`` and ``std_msgs``: the shapes the
    bus uses, with names the tests can read back."""

    class Executor:
        """What ``rclpy`` hands a bus: ``ready`` holds what waits on the wire,
        one callback per visit; ``waits`` is how long each visit was allowed."""

        def __init__(self):
            self.ready: deque[Callable[[], None]] = deque()
            self.waits: list[float | None] = []

        def add_node(self, node):
            node.executor = self

        def spin_once(self, timeout_sec=None):
            self.waits.append(timeout_sec)
            if self.ready:
                self.ready.popleft()()

    qos = types.ModuleType("rclpy.qos")
    qos.DurabilityPolicy = Stub(TRANSIENT_LOCAL="transient local", VOLATILE="volatile")
    qos.HistoryPolicy = Stub(KEEP_LAST="keep last")
    qos.ReliabilityPolicy = Stub(RELIABLE="reliable", BEST_EFFORT="best effort")
    qos.QoSProfile = lambda **profile: profile
    executors = types.ModuleType("rclpy.executors")
    executors.SingleThreadedExecutor = Executor
    messages = types.ModuleType("std_msgs.msg")
    messages.String = lambda data: Stub(data=data)
    rclpy = types.ModuleType("rclpy")
    rclpy.__path__ = []
    std_msgs = types.ModuleType("std_msgs")
    std_msgs.__path__ = []
    for name, module in (
        ("rclpy", rclpy),
        ("rclpy.executors", executors),
        ("rclpy.qos", qos),
        ("std_msgs", std_msgs),
        ("std_msgs.msg", messages),
    ):
        monkeypatch.setitem(sys.modules, name, module)
    return Node()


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


def test_each_topic_travels_as_its_policy_says(node):
    RosBus(node, "/omo", publish=TOPICS)
    for topic in TOPICS:
        _type, name, profile = node.publishers[f"/omo/{topic}"].args
        keep, reliable = POLICY[topic]
        assert profile == {
            "history": "keep last",
            "depth": 1,
            "reliability": "reliable" if reliable else "best effort",
            "durability": "transient local" if keep else "volatile",
        }


def test_the_publishers_named_up_front_are_made_before_any_message(node):
    bus = RosBus(node, publish=("command", "reset"))
    assert set(node.publishers) == {"/omo/command", "/omo/reset"}
    first = node.publishers["/omo/command"]

    bus.publish("command", "{}")
    bus.publish("receipt", "{}")

    assert node.publishers["/omo/command"] is first and first.sent == ["{}"]  # one publisher serves a topic
    assert set(node.publishers) == {"/omo/command", "/omo/reset", "/omo/receipt"}


def test_a_subscription_hands_its_callback_the_text(node):
    bus = RosBus(node)
    heard = []
    bus.subscribe("state", heard.append)

    node.subscriptions["/omo/state"].args[2](Stub(data="{}"))

    assert heard == ["{}"]


def test_a_timer_hands_its_callback_nothing(node):
    """As Humble's executor calls it: given a callback that took the timer,
    the node died on its first period (2026-12-10)."""
    bus = RosBus(node)
    fired = []
    bus.every(0.02, lambda: fired.append(bus.now))

    period, callback = node.timers[0].args
    assert period == 0.02
    callback()
    callback(object())  # whatever a distro hands a timer is not passed on
    assert len(fired) == 2


def test_a_spin_ends_once_something_was_handed_over(node):
    """A spin that ran its whole length whatever arrived had the host through
    most of a control period before it saw a receipt that came in 4 ms
    (2026-12-10)."""
    bus = RosBus(node)
    heard = []
    bus.subscribe("state", heard.append)
    node.executor.ready.append(lambda: node.subscriptions["/omo/state"].args[2](Stub(data="{}")))

    bus.spin(1.0)

    assert heard == ["{}"]
    assert node.executor.waits == [pytest.approx(1.0)]  # one visit: the message ended it


def test_a_timer_callback_ends_a_spin_as_well(node):
    bus = RosBus(node)
    fired = []
    bus.every(0.02, lambda: fired.append(1))
    node.executor.ready.append(node.timers[0].args[1])

    bus.spin(1.0)

    assert fired == [1]
    assert node.executor.waits == [pytest.approx(1.0)]


def test_a_spin_with_nothing_to_hand_over_waits_its_whole_length(node):
    bus = RosBus(node)
    started = time.monotonic()

    bus.spin(0.02)

    assert time.monotonic() - started >= 0.02
    assert node.executor.waits[0] == pytest.approx(0.02, abs=1e-3)  # less a few µs of bookkeeping
    assert len(node.executor.waits) > 1  # it kept looking until the deadline
