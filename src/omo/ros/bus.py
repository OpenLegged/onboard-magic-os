""":class:`omo.bus.Bus` on one ROS 2 node: every topic is a
``std_msgs/String`` named ``NAMESPACE/topic``.

How a sample travels is decided here, per topic, and not inherited from the
middleware: the adapter's description is kept for a host that joins late; the
state stream is best effort, because a state that arrives late is worth
nothing and the next one is one period away; commands, receipts and reset
requests are reliable.
"""

from __future__ import annotations

import time
from collections.abc import Callable

from .._errors import OmoError
from ..bus import COMMAND, INFO, RECEIPT, RESET, STATE

#: topic -> (kept for a late subscriber?, delivered reliably?)
POLICY = {
    INFO: (True, True),
    STATE: (False, False),
    COMMAND: (False, True),
    RECEIPT: (False, True),
    RESET: (False, True),
}


def require_ros():
    """The ``rclpy`` module, or an error that says what to do about it."""
    try:
        import rclpy
    except ImportError as error:
        raise OmoError(
            "ROS 2 is not available to this interpreter; start it from a ROS 2 shell "
            "(source /opt/ros/<distro>/setup.bash)"
        ) from error
    return rclpy


def topic_name(namespace: str, topic: str) -> str:
    """The full topic name, as a subscriber elsewhere writes it."""
    root = namespace.strip("/")
    return f"/{root}/{topic}" if root else f"/{topic}"


class RosBus:
    """``publish`` names the topics this node will publish. Their publishers
    are made here and not at the first message: a publisher made at its
    first message sends that message before the other side knows it exists,
    and whether it is delivered is then the middleware's to decide."""

    def __init__(self, node, namespace: str = "/omo", *, publish: tuple[str, ...] = ()):
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self._node = node
        self._string = String
        self._namespace = namespace
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        self._handled = 0  # callbacks that ran, subscriptions' and timers' alike
        self._publishers: dict[str, object] = {topic: self._publisher(topic) for topic in publish}

    def name(self, topic: str) -> str:
        return topic_name(self._namespace, topic)

    @property
    def now(self) -> float:
        return time.monotonic()

    def publish(self, topic: str, text: str, *, keep: bool = False) -> None:
        publisher = self._publishers.get(topic)
        if publisher is None:
            publisher = self._publishers[topic] = self._publisher(topic)
        publisher.publish(self._string(data=text))

    def _publisher(self, topic: str):
        return self._node.create_publisher(self._string, self.name(topic), _qos(topic))

    def subscribe(
        self, topic: str, callback: Callable[[str], None], *, keep: bool = False
    ) -> None:
        # ``keep`` needs no code here: the subscription's durability policy is
        # what hands a late subscriber the kept message.
        def on_message(message) -> None:
            self._handled += 1
            callback(message.data)

        self._node.create_subscription(self._string, self.name(topic), on_message, _qos(topic))

    def every(self, period: float, callback: Callable[[], None]) -> None:
        # The callback gets nothing whatever rclpy hands a timer: on Humble
        # that is nothing, and one that took the timer raised on its first
        # period (2026-12-10).
        def on_period(*_ignored) -> None:
            self._handled += 1
            callback()

        self._node.create_timer(period, on_period)

    def spin(self, seconds: float) -> None:
        """Until a callback ran or ``seconds`` passed. Whoever spins is waiting
        for a message: running the whole length whatever arrived held the
        host back through most of a control period on a real board
        (2026-12-10)."""
        if not seconds > 0:
            raise ValueError(f"seconds must be positive, not {seconds!r}")
        deadline = self.now + seconds
        while True:
            remaining = deadline - self.now
            if remaining <= 0:
                return
            handled = self._handled
            self._executor.spin_once(timeout_sec=remaining)
            if self._handled != handled:
                return

    def spin_forever(self) -> None:
        """Until the node is shut down."""
        self._executor.spin()


def _qos(topic: str):
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    keep, reliable = POLICY[topic]
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if keep else DurabilityPolicy.VOLATILE,
    )
