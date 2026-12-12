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


#: What a spin ends with once the node was shut down.
_SHUT_DOWN = "this node is shut down; nothing more goes out on it or comes in"

#: How long :meth:`RosBus.spin_forever` waits before it looks whether the bus
#: was closed.
_SLICE = 0.1


class RosBus:
    """``publish`` names the topics this node will publish. Their publishers
    are made here and not at the first message: a publisher made at its
    first message sends that message before the other side knows it exists,
    and whether it is delivered is then the middleware's to decide.

    A node whose context was shut down — on Humble a Ctrl-C does that under
    whatever the node is doing at that moment — is a bus that is down:
    nothing published from then on goes out, no callback runs,
    :meth:`spin` ends with an error and :meth:`spin_forever` returns.

    :meth:`close` ends a bus that is spinning, from another thread, and
    leaves the node to whoever made it: a relay ends this way when the
    adapter's stream is gone. It waits in slices, so that the end is never
    more than :data:`_SLICE` away, whatever the middleware does or does not
    wake a waiting executor for."""

    def __init__(self, node, namespace: str = "/omo", *, publish: tuple[str, ...] = ()):
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self._node = node
        self._string = String
        self._namespace = namespace
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        self._handled = 0  # callbacks that ran, subscriptions' and timers' alike
        self._closed = False
        self._publishers: dict[str, object] = {topic: self._publisher(topic) for topic in publish}

    def name(self, topic: str) -> str:
        return topic_name(self._namespace, topic)

    @property
    def now(self) -> float:
        return time.monotonic()

    def publish(self, topic: str, text: str, *, keep: bool = False) -> None:
        if not self._up():
            return
        publisher = self._publishers.get(topic)
        if publisher is None:
            publisher = self._publishers[topic] = self._publisher(topic)
        try:
            publisher.publish(self._string(data=text))
        except Exception:
            if self._up():
                raise
            # Shut down between the look above and the publish: the node is
            # done, and nothing more goes out on it.

    def close(self) -> None:
        """End a bus that is spinning, from any thread. The node stays its
        owner's to destroy: this shuts nothing down."""
        self._closed = True

    def _publisher(self, topic: str):
        return self._node.create_publisher(self._string, self.name(topic), _qos(topic))

    def subscribe(
        self, topic: str, callback: Callable[[str], None], *, keep: bool = False
    ) -> None:
        # ``keep`` needs no code here: the subscription's durability policy is
        # what hands a late subscriber the kept message.
        def on_message(message) -> None:
            if self._up():
                self._handled += 1
                callback(message.data)

        self._node.create_subscription(self._string, self.name(topic), on_message, _qos(topic))

    def every(self, period: float, callback: Callable[[], None]) -> None:
        # The callback gets nothing whatever rclpy hands a timer: on Humble
        # that is nothing, and one that took the timer raised on its first
        # period (2026-12-10).
        def on_period(*_ignored) -> None:
            if self._up():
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
        self._require_up()
        deadline = self.now + seconds
        while True:
            remaining = deadline - self.now
            if remaining <= 0:
                return
            handled = self._handled
            try:
                self._executor.spin_once(timeout_sec=remaining)
            except Exception as error:
                if not self._up():
                    raise OmoError(_SHUT_DOWN) from error
                raise
            if self._handled != handled:
                return

    def spin_forever(self) -> None:
        """Until the node is shut down or the bus is closed. A Ctrl-C in the
        node's terminal is the first, and on Humble it does not come as
        ``KeyboardInterrupt``: the context is shut down under whatever the
        executor is doing, and the executor fails right there — in its wait,
        in a callback or on its next wait set (a real board, 2026-12-11). It
        is the end asked for, and not a failure."""
        while self._up() and not self._closed:
            try:
                self.spin(_SLICE)
            except OmoError:
                if self._up():
                    raise

    def _up(self) -> bool:
        """Whether the node can still talk. On Humble a Ctrl-C shuts its
        context down under whatever it is doing at that moment, and the next
        publish fails in the middleware (a real board, 2026-12-11)."""
        return self._node.context.ok()

    def _require_up(self) -> None:
        if not self._up():
            raise OmoError(_SHUT_DOWN)


def _qos(topic: str):
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    keep, reliable = POLICY[topic]
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if keep else DurabilityPolicy.VOLATILE,
    )
