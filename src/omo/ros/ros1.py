"""rospy transport for the common HIL and hardware endpoints.

rospy owns one process-wide node. Each session owns only its subscriptions,
publishers and timers. Network callbacks enqueue work, never run the controller.
"""

from __future__ import annotations

import sys
import threading
from collections import deque
from collections.abc import Callable
from concurrent.futures import Future
from contextlib import ExitStack
from typing import NamedTuple

from .. import _clock as time
from .._errors import AdapterError, AuthorityError
from .ros1_graph import Ros1Graph, check_master

_init_lock = threading.Lock()


class _Delivery(NamedTuple):
    arrival: float
    stamp: int
    message: object
    callback: Callable


def shutdown_ros1():
    """Only at process exit. rospy cannot reinitialize after signal_shutdown."""
    import rospy

    # Unregister roscpp services before a local Master can disappear.
    native = sys.modules.get("omo._ros1_native")
    if native is not None:
        native.shutdown()
    if rospy.core.is_initialized() and not rospy.is_shutdown():
        rospy.signal_shutdown("OMO process exiting")


class _Publisher:
    def __init__(self, publisher):
        self._publisher = publisher
        self.receiver = None
        self.watch = None

    def get_subscription_count(self):
        if self.receiver is not None:
            # A recorder does not prove the driver completed the TCPROS
            # handshake. rospy stores its caller ID as the endpoint ID.
            return int(self._publisher.impl.has_connection(self.receiver))
        return self._publisher.get_num_connections()

    def publish(self, message):
        if self.receiver is not None:
            # Encoding can outlive the graph check at the start of the tick.
            if self.watch is None or not self.get_subscription_count():
                raise AuthorityError("joint_command: configured ROS 1 driver disconnected")
            self.watch.check()
        self._publisher.publish(message)

    def unregister(self):
        self._publisher.unregister()


class _Client:
    """A blocking rospy service call must not block the supervisor's deadline."""

    def __init__(self, node, service, name):
        self._node = node
        self._name = name
        self.md5sum = service._md5sum
        self._proxy = node._ros.ServiceProxy(name, service)

    def wait_for_service(self, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while self._node.ok():
            self._node.refresh_graph()
            if self._node.has_service(self._name):
                return True  # The port probes the typed provider next.
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(.04, remaining))
        return False

    def call_async(self, request):
        future = Future()

        def call():
            try:
                result = self._proxy(request)
            except Exception as exc:
                future.set_exception(AdapterError(f"ROS 1 service call failed: {exc}"))
            else:
                future.set_result(result)

        threading.Thread(target=call, daemon=True, name="omo-ros1-service").start()
        return future

    def close(self):
        self._proxy.close()


class Ros1Node(Ros1Graph):
    ros_version = 1

    def __init__(self, name):
        import rospy

        with _init_lock:
            if not rospy.core.is_initialized():
                # init_node otherwise retries missing masters forever.
                check_master()
                rospy.init_node(name, argv=[], anonymous=True, disable_signals=True, disable_rosout=True)
            if rospy.is_shutdown():
                raise AdapterError("ROS 1 context is shut down")
        super().__init__(rospy)
        self._ros = rospy
        self.context = self
        self._condition = threading.Condition()
        self._closed = False
        self._timers = []
        self._pending = []
        self._publishers = set()
        self._resources = ExitStack()
        self._resources.callback(self.close_graph)

    def ok(self):
        return not self._closed and not self._ros.is_shutdown()

    def get_fully_qualified_name(self):
        return self._ros.get_name()

    def now_ns(self):
        return self._ros.Time.now().to_nsec()

    def reception(self, message, endpoint):
        """Trust a packet only from the typed connection bound at discovery."""
        header = getattr(message, "_connection_header", None) or {}
        topic = endpoint["name"]
        if (not endpoint["node"] or header.get("callerid") != endpoint["node"]
                or header.get("type") != endpoint["type"].replace("/msg/", "/")
                or header.get("md5sum") != message._md5sum):
            raise AdapterError(f"{topic}: unexpected ROS 1 publisher or message definition")
        durability = (endpoint["qos"] or {}).get("durability")
        if durability and header.get("latching", "0") != ("1" if durability == "transient_local" else "0"):
            raise AdapterError(f"{topic}: ROS 1 latching differs from sim2real.yaml")
        return self.received

    def create_publisher(self, message_type, name, qos):
        pub = _Publisher(self._ros.Publisher(
            name, message_type, queue_size=qos["depth"], tcp_nodelay=True,
            latch=qos["durability"] == "transient_local",
        ))
        self._publishers.add(pub)
        self._resources.callback(self.destroy_publisher, pub)
        return pub

    def destroy_publisher(self, publisher):
        if publisher not in self._publishers:
            return False
        publisher.unregister()
        self._publishers.remove(publisher)
        return True

    def bind_writer(self, publisher, receiver):
        publisher.receiver = receiver

    def watch_output(self, inputs, commands, publishers):
        watch = self.watch(inputs, commands)
        for writer in publishers:
            writer.watch = watch
        return watch

    def create_client(self, service, name):
        client = _Client(self, service, name)
        self._resources.callback(client.close)
        return client

    def create_subscription(self, message_type, name, callback, qos):
        pending = deque(maxlen=qos["depth"])

        def enqueue(message):
            # Retain the receive times even when spin_once is delayed. A
            # queued measurement must never acquire a new freshness deadline.
            with self._condition:
                if not self._closed:
                    pending.append(_Delivery(time.monotonic(), self.now_ns(), message, callback))
                    self._condition.notify()

        self._pending.append(pending)
        sub = self._ros.Subscriber(name, message_type, enqueue, queue_size=qos["depth"], tcp_nodelay=True)
        self._resources.callback(sub.unregister)
        return sub

    def create_timer(self, period, callback):
        with self._condition:
            self._timers.append((time.monotonic() + period, period, callback))
            self._condition.notify()

    def spin_once(self, *, timeout_sec):
        """Run at most one callback on the caller's thread, in arrival order."""
        deadline = time.monotonic() + timeout_sec
        with self._condition:
            while self.ok():
                now = time.monotonic()
                timer = min(self._timers, key=lambda entry: entry[0], default=None)
                ready = min((q for q in self._pending if q), key=lambda q: q[0].arrival, default=None)
                if ready and (timer is None or ready[0].arrival < timer[0]):
                    arrival, stamp, message, callback = ready.popleft()
                    self.received = arrival, stamp
                    args = (message,)
                    break
                if timer and timer[0] <= now:
                    due, period, callback = timer
                    self._timers.remove(timer)
                    self._timers.append((max(due + period, now), period, callback))
                    args = ()
                    break
                if deadline <= now:
                    return False
                wake = min(deadline, timer[0]) if timer else deadline
                self._condition.wait(min(wake - now, .1))
            else:
                raise AdapterError("ROS 1 node shut down")
        callback(*args)
        return True

    def destroy_node(self):
        with self._condition:
            self._closed = True
            self._pending.clear()
            self._timers.clear()
            self._condition.notify_all()
        self._resources.close()
