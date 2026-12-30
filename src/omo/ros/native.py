"""Shared native endpoints and the board-built ROS 2 transport."""
from __future__ import annotations

from importlib import import_module
from types import SimpleNamespace

from .._errors import AdapterError


def open_node(name, namespace="/", *, local=False, bare_dds=False):
    # A missing SDK leaves a portable install. Never hide a broken binary,
    # invalid mapping or a partially initialized native node by switching I/O.
    try:
        api = import_module("omo._ros_native")
    except ModuleNotFoundError as exc:
        if exc.name != "omo._ros_native":
            raise
        return None
    # Select rclpy before opening any endpoints if this build only supports named peers.
    if bare_dds and not hasattr(api, "bind_dds_reader"):
        return None
    return NativeNode(api, name, namespace, local)


class Publisher:
    def __init__(self, owner, index):
        self.owner, self.index = owner, index

    def get_subscription_count(self):
        return self.owner.api.count(self.owner.handle, self.index)

    def prepare(self, values, *joints):
        try:
            return self.owner.api.prepare(self.owner.handle, self.index, values, *joints)
        except (TypeError, ValueError, OverflowError, RuntimeError) as exc:
            raise AdapterError(f"cannot populate ROS message: {exc}") from exc

    def publish(self, prepared):
        self.owner.api.publish(self.owner.handle, self.index, prepared)


class NativeNode:
    """One native wait set. ROS service discovery and RPCs stay on rclpy."""

    def __init__(self, api, name, namespace, local):
        self.api = api
        self.name = name
        self.full_name = f"{namespace.rstrip('/')}/{name}"
        self.handle = api.open_node(name, namespace, local)
        self.callbacks = {}
        self._rpc = self._executor = None

    def get_fully_qualified_name(self):
        return self.full_name

    def get_node_names_and_namespaces(self):
        # Service lookup and enumeration must see the same discovery graph.
        if self._rpc is not None:
            return self._rpc.get_node_names_and_namespaces()
        return self.api.nodes(self.handle)

    def _peers(self, topic, publishers):
        from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

        peers = []
        for name, ns, kind, r, d, depth, *gid in self.api.graph(self.handle, topic, publishers):
            qos = SimpleNamespace(reliability=ReliabilityPolicy(r), durability=DurabilityPolicy(d), depth=depth)
            # Older extensions provide six columns and can still serve named nodes.
            peers.append(SimpleNamespace(node_name=name, node_namespace=ns, topic_type=kind,
                                         endpoint_gid=gid[0] if gid else None, qos_profile=qos))
        return peers

    def bind_dds_reader(self, index, gid):
        self.api.bind_dds_reader(self.handle, index, gid)

    def get_publishers_info_by_topic(self, topic):
        return self._peers(topic, True)

    def get_subscriptions_info_by_topic(self, topic):
        return self._peers(topic, False)

    def _endpoint(self, write, message_type, topic, qos):
        from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

        # Foxy's short names are aliases. Only these four policies have a native encoding.
        if qos.reliability not in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT):
            raise AdapterError(f"unsupported ROS QoS reliability: {qos.reliability}")
        if qos.durability not in (DurabilityPolicy.TRANSIENT_LOCAL, DurabilityPolicy.VOLATILE):
            raise AdapterError(f"unsupported ROS QoS durability: {qos.durability}")
        return self.api.endpoint(self.handle, write, message_type, topic, qos.depth,
                                 qos.reliability == ReliabilityPolicy.RELIABLE,
                                 qos.durability == DurabilityPolicy.TRANSIENT_LOCAL)

    def check_message(self, kind):
        self.api.check_message(kind)

    def create_publisher(self, message_type, topic, qos):
        return Publisher(self, self._endpoint(True, message_type, topic, qos))

    def destroy_publisher(self, publisher):
        return publisher.owner is self and self.api.remove_writer(self.handle, publisher.index)

    def create_subscription(self, message_type, topic, callback, qos):
        index = self._endpoint(False, message_type, topic, qos)
        self.callbacks[index] = callback
        return index

    def latest(self, index):
        return self.api.latest(self.handle, index)

    def spin_once(self, *, timeout_sec):
        if self._executor is not None:
            self._executor.spin_once(timeout_sec=0.)
            timeout_sec = min(timeout_sec, .005)
        index = self.api.poll(self.handle, max(0, int(timeout_sec * 1e9)))
        if index is not None:
            callback = self.callbacks[index]
            if callback is not None:
                callback(self.latest(index)[2])
            return True
        return False

    def enable_services(self):
        if self._rpc is not None:
            return
        import rclpy

        self._rpc = rclpy.create_node(self.name + "_rpc", use_global_arguments=False,
                                      enable_rosout=False, start_parameter_services=False)

    def create_client(self, service, topic):
        from rclpy.executors import SingleThreadedExecutor

        self.enable_services()
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._rpc)
        return self._rpc.create_client(service, topic)

    def get_service_names_and_types_by_node(self, name, namespace):
        self.enable_services()
        return self._rpc.get_service_names_and_types_by_node(name, namespace)

    def destroy_node(self):
        if self._executor is not None:
            self._executor.shutdown()
        if self._rpc is not None:
            self._rpc.destroy_node()
        self._executor = self._rpc = None
        self.callbacks.clear()
        self.handle = None


def simulation_node(name, namespace):
    node = open_node(name, namespace, local=True)
    if node is not None:
        return node
    from rclpy.node import Node

    return Node(name, namespace=namespace, use_global_arguments=False,
                enable_rosout=False, start_parameter_services=False)
