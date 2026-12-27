"""One executor and its typed endpoints, shared by HIL and device I/O."""

from __future__ import annotations

import time
from collections.abc import Callable

from .native import NativeNode


class RosEndpoints:
    """The caller owns the node, its context and the message codecs."""

    def __init__(self, node):
        self._node = node
        self.native = isinstance(node, NativeNode)
        self.ros1 = getattr(node, "ros_version", None) == 1
        if self.native or self.ros1:
            self.executor = node
            self._shutdown = None
            return
        from rclpy.executors import SingleThreadedExecutor

        self.executor = SingleThreadedExecutor()
        self._shutdown = getattr(self.executor, "shutdown", None)
        try:
            self.executor.add_node(node)
        except BaseException:
            self.close()
            raise

    def subscribe(self, message_type, name, callback, qos):
        return self._node.create_subscription(message_type, name, callback, qos)

    def publisher(self, message_type, name, qos):
        return self._node.create_publisher(message_type, name, qos)

    @staticmethod
    def wait_for_receiver(publisher, timeout: float, *, active: Callable[[], bool] | None = None,
                          interval: float = .002) -> bool:
        """Wait for discovery before first use, outside the control loop."""
        deadline = time.monotonic() + timeout
        while not publisher.get_subscription_count():
            if active is not None and not active():
                return False
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            time.sleep(min(interval, remaining))
        return True

    @staticmethod
    def publish(publisher, message) -> None:
        """Publish the prepared message once. The caller handles transport failures."""
        publisher.publish(message)

    def poll_latest(self, ready: Callable[[], bool]) -> None:
        # A zero-time spin can finish the previous executor iteration without
        # polling DDS. Allow one more nonblocking poll if nothing arrived.
        self.executor.spin_once(timeout_sec=0.)
        if not ready():
            self.executor.spin_once(timeout_sec=0.)

    def close(self) -> None:
        """Release the executor once the caller has stopped spinning it."""
        shutdown, self._shutdown = self._shutdown, None
        if shutdown is not None:
            shutdown()
