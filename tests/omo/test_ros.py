"""The ROS 2 shell's ROS-free part: it imports without ROS 2, says what to do
when ROS 2 is missing, names its topics and how each one travels — and,
against a stand-in for the two ``rclpy`` pieces it uses, what it asks of a
node. The nodes themselves can only run where ROS 2 is."""
from __future__ import annotations

import importlib
import sys
import threading
import time
import types
from collections import deque
from collections.abc import Callable

import pytest

from omo._cli import main
from omo._errors import OmoError
from omo.bus import TOPICS
from omo.ros.bus import POLICY, RosBus, require_ros, topic_name
from tests.omo.conftest import hide_ros


class Stub:
    def __init__(self, **names):
        self.__dict__.update(names)


class Entity:
    def __init__(self, *args):
        self.args = args


class Publisher(Entity):
    """What ``rclpy`` makes for a topic. ``fails``, once set, is what every
    publish ends in — as it does once the node was shut down."""

    def __init__(self, node, *args):
        super().__init__(*args)
        self.node = node
        self.sent: list[str] = []
        self.fails: Callable[[object], None] | None = None

    def publish(self, message):
        self.sent.append(message.data)
        if self.fails is not None:
            self.fails(message)
        if self.node.graph is not None:
            self.node.graph.offer(self, message.data)


class Context:
    """What ``rclpy`` shuts down under a node on a Ctrl-C (Humble)."""

    def __init__(self):
        self.up = True

    def ok(self):
        return self.up


class Node:
    """What ``rclpy`` hands a bus; every call is kept with its arguments."""

    def __init__(self, *args):
        self.name = args[0] if args else None  # the name a command gives its node
        self.destroyed = False
        self.context = Context()
        self.publishers: dict[str, Publisher] = {}
        self.subscriptions: dict[str, Entity] = {}
        self.timers: list[Entity] = []
        self.graph = None  # the stand-in for the middleware, if nodes should reach each other
        self.executor = None

    def create_publisher(self, message_type, topic, qos):
        self.publishers[topic] = publisher = Publisher(self, message_type, topic, qos)
        return publisher

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscriptions[topic] = Entity(message_type, topic, callback, qos)
        if self.graph is not None:
            self.graph.joined(self, topic)

    def create_timer(self, period, callback):
        self.timers.append(Entity(period, callback))

    def destroy_node(self):
        self.destroyed = True
        self.context.up = False


class Graph:
    """What the middleware does between the nodes on it: a published message
    reaches each subscription of every other node in that node's next spin,
    and one published as kept reaches a subscription made later. Nodes that
    are not on one graph do not reach each other."""

    def __init__(self, *nodes: Node):
        self.nodes = nodes
        self.kept: dict[str, str] = {}  # topic -> the last message published to be kept
        for node in nodes:
            node.graph = self

    def offer(self, publisher: Publisher, text: str) -> None:
        _type, topic, profile = publisher.args
        if profile["durability"] == "transient local":
            self.kept[topic] = text
        for node in self.nodes:
            if node is not publisher.node and topic in node.subscriptions:
                self.hand(node, topic, text)

    def joined(self, node: Node, topic: str) -> None:
        if topic in self.kept:
            self.hand(node, topic, self.kept[topic])

    @staticmethod
    def hand(node: Node, topic: str, text: str) -> None:
        """One message waiting on the wire of ``node``: its next spin takes it."""
        callback = node.subscriptions[topic].args[2]
        node.executor.hand(lambda: callback(Stub(data=text)))


def stand_in(monkeypatch) -> type[Node]:
    """Put the stand-in for ``rclpy`` and ``std_msgs`` in place for the test:
    the shapes the bus uses, with names the tests can read back. It makes
    nodes."""

    hide_ros(monkeypatch)
    monkeypatch.setattr(importlib.import_module("omo.ros.native"), "open_node", lambda *args, **kwargs: None)

    class Executor:
        """What ``rclpy`` hands a bus: ``ready`` holds what waits on the wire,
        one callback per visit; ``waits`` is how long each visit was allowed.
        A visit waits as rclpy's does — until something is ready or its time
        is up — and ``failure``, once set, is what every visit ends with, as
        rclpy's do when the node was shut down under them."""

        def __init__(self):
            self.ready: deque[Callable[[], None]] = deque()
            self.waits: list[float | None] = []
            self.failure: BaseException | None = None
            self._wake = threading.Condition()

        def add_node(self, node):
            node.executor = self

        def hand(self, callback: Callable[[], None]) -> None:
            """One more callback waiting on the wire: the next visit runs it."""
            with self._wake:
                self.ready.append(callback)
                self._wake.notify()

        def spin_once(self, timeout_sec=None):
            self.waits.append(timeout_sec)
            with self._wake:
                if self.failure is None:
                    self._wake.wait_for(lambda: self.ready, timeout_sec)
            if self.failure is not None:
                raise self.failure
            if self.ready:
                self.ready.popleft()()

    executors = types.ModuleType("rclpy.executors")
    executors.SingleThreadedExecutor = Executor
    qos = types.ModuleType("rclpy.qos")
    qos.DurabilityPolicy = Stub(TRANSIENT_LOCAL="transient local", VOLATILE="volatile")
    qos.HistoryPolicy = Stub(KEEP_LAST="keep last")
    qos.ReliabilityPolicy = Stub(RELIABLE="reliable", BEST_EFFORT="best effort")
    qos.QoSProfile = lambda **profile: profile
    messages = types.ModuleType("std_msgs.msg")
    messages.String = lambda data: Stub(data=data)
    rclpy = types.ModuleType("rclpy")
    rclpy.__path__ = []
    rclpy.init = lambda *args, **options: None
    rclpy.try_shutdown = lambda *args, **options: None
    signals = types.ModuleType("rclpy.signals")
    signals.SignalHandlerOptions = Stub(NO="none", ALL="rclpy's own")
    node = types.ModuleType("rclpy.node")
    node.Node = Node
    std_msgs = types.ModuleType("std_msgs")
    std_msgs.__path__ = []
    for name, module in (
        ("rclpy", rclpy),
        ("rclpy.executors", executors),
        ("rclpy.qos", qos),
        ("rclpy.signals", signals),
        ("rclpy.node", node),
        ("std_msgs", std_msgs),
        ("std_msgs.msg", messages),
    ):
        monkeypatch.setitem(sys.modules, name, module)
    return Node


@pytest.fixture
def node(monkeypatch):
    """A node, under the stand-in for ``rclpy`` and ``std_msgs``."""
    return stand_in(monkeypatch)()


def test_the_shell_imports_without_ros_2(monkeypatch):
    for name in ("omo.ros.sim", "omo.ros.bus", "omo.ros"):
        monkeypatch.delitem(sys.modules, name, raising=False)
    hide_ros(monkeypatch)
    assert importlib.import_module("omo.ros.sim").run


def test_a_missing_ros_2_is_named_with_what_to_do(monkeypatch):
    hide_ros(monkeypatch)
    with pytest.raises(OmoError, match="ROS 2 is not available to this interpreter; start it from a ROS 2 shell"):
        require_ros()


def test_the_ros_host_keeps_the_interrupt_for_itself(monkeypatch, capsys, tmp_path):
    """rclpy's own handler shuts the context down under the node (Humble), and
    the host's stop frame cannot be sent from a bus that is gone: it asks for
    no handler, and ends the run on the interrupt as on a stop."""
    stand_in(monkeypatch)
    asked = []
    monkeypatch.setattr(sys.modules["rclpy"], "init", lambda *args, **options: asked.append(options))
    assert main(["ros", "host", str(tmp_path / "missing"), "--timeout", "0.2"]) == 1
    assert asked == [{"signal_handler_options": sys.modules["rclpy.signals"].SignalHandlerOptions.NO}]
    assert capsys.readouterr().err == (
        "omo: error: no description and first state from the adapter within 0.2 s\n"
    )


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
    assert node.executor.waits == [pytest.approx(1.0, abs=1e-3)]  # one visit: the message ended it


def test_a_timer_callback_ends_a_spin_as_well(node):
    bus = RosBus(node)
    fired = []
    bus.every(0.02, lambda: fired.append(1))
    node.executor.ready.append(node.timers[0].args[1])

    bus.spin(1.0)

    assert fired == [1]
    assert node.executor.waits == [pytest.approx(1.0, abs=1e-3)]


def test_a_spin_with_nothing_to_hand_over_waits_its_whole_length(node):
    bus = RosBus(node)
    started = time.monotonic()

    bus.spin(0.02)

    assert time.monotonic() - started >= 0.02
    assert node.executor.waits[0] == pytest.approx(0.02, abs=1e-3)  # less a few µs of bookkeeping
    assert len(node.executor.waits) == 1  # one visit, which nothing ended sooner


def test_spinning_forever_ends_when_a_signal_shut_the_node_down(node):
    """A Ctrl-C shut the sim node's context down under the executor, and the
    node went out with whatever rclpy failed with there, exit 1 (a real
    board, 2026-12-11)."""
    bus = RosBus(node)
    node.executor.failure = RuntimeError("failed to initialize wait set: the context is not valid")
    node.context.up = False

    bus.spin_forever()  # nothing comes out of it: the caller's cleanup follows


def test_nothing_else_is_taken_for_the_node_being_shut_down(node):
    bus = RosBus(node)
    node.executor.failure = RuntimeError("a callback failed")

    with pytest.raises(RuntimeError, match="a callback failed"):
        bus.spin_forever()


def test_nothing_runs_on_a_node_that_was_shut_down(node):
    """The Ctrl-C shut the context down under a callback that was running,
    and that callback's publish failed in the middleware (a real board,
    2026-12-11)."""
    bus = RosBus(node, publish=("command",))
    heard = []
    fired = []
    bus.subscribe("state", heard.append)
    bus.every(0.02, lambda: fired.append(1))
    node.context.up = False

    node.subscriptions["/omo/state"].args[2](Stub(data="{}"))
    node.timers[0].args[1]()
    bus.publish("command", "{}")

    assert heard == [] and fired == []
    assert node.publishers["/omo/command"].sent == []


def test_a_spin_on_a_shut_down_node_says_so_and_ends_at_once(node):
    bus = RosBus(node)
    node.context.up = False

    with pytest.raises(OmoError, match="shut down"):
        bus.spin(1.0)
    assert node.executor.waits == []  # it did not wait the second out


def test_the_executor_shutting_the_node_down_under_a_spin_is_told_the_same(node):
    bus = RosBus(node)
    node.executor.failure = RuntimeError("failed to initialize wait set: the context is not valid")
    node.context.up = False

    with pytest.raises(OmoError, match="shut down"):
        bus.spin(1.0)


def test_a_closed_bus_ends_its_spin_forever_from_another_thread(node):
    """A relay ends its ROS 2 side this way once the adapter's stream is gone
    (``omo.wire.relay``). The middleware is not asked to wake a waiting
    executor: the bus looks for itself, once a slice."""
    bus = RosBus(node)
    spinning = threading.Thread(target=bus.spin_forever, daemon=True)
    spinning.start()
    time.sleep(0.03)

    bus.close()

    spinning.join(5)
    assert not spinning.is_alive()
    assert max(node.executor.waits) <= 0.1
    assert node.context.up  # the node is its maker's to destroy: closing the bus shuts nothing down


def test_a_publish_that_lands_on_a_shut_down_node_is_not_a_failure(node):
    """The context was shut down between the bus's look and its publish —
    under a callback, and from another thread through a relay — and the
    middleware failed the publish (a real board, 2026-12-11)."""
    bus = RosBus(node, publish=("state",))

    def shut_down_under(message):
        node.context.up = False
        raise RuntimeError("publisher's context is invalid")

    node.publishers["/omo/state"].fails = shut_down_under
    bus.publish("state", "{}")  # the node is done, and nothing more goes out on it

    def breaks(message):
        raise RuntimeError("the middleware broke")

    node.context.up = True
    node.publishers["/omo/state"].fails = breaks
    with pytest.raises(RuntimeError, match="the middleware broke"):  # a node that is up owes it
        bus.publish("state", "{}")


def test_two_nodes_on_one_graph_reach_each_other_as_the_middleware_has_it(monkeypatch):
    """The stand-in for the middleware itself, for chains that cross nodes:
    what one node publishes reaches the other's subscription in its next
    spin, and what was kept reaches a subscription made later."""
    make = stand_in(monkeypatch)
    adapter, host = make(), make()
    Graph(adapter, host)
    left = RosBus(adapter, publish=("info",))
    left.publish("info", "what it is", keep=True)  # nobody listens yet
    left.publish("command", "goes nowhere: no node takes it")

    heard = []
    right = RosBus(host)
    right.subscribe("info", heard.append, keep=True)
    right.subscribe("state", heard.append)
    assert heard == []  # nothing is delivered where it is subscribed: in a spin
    right.spin(0.05)
    assert heard == ["what it is"]  # the kept one, and not the command nobody took

    left.publish("state", "where it is")
    right.spin(0.05)
    assert heard == ["what it is", "where it is"]
    assert adapter.publishers["/omo/command"].sent == ["goes nowhere: no node takes it"]
