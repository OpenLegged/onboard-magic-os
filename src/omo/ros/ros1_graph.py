"""Bounded ROS 1 graph queries for the shared inspection and live port checks.

The master lists node names, but its topic type cache is not authoritative for
individual subscriptions, and it does not store service types. Resolve those
at the peer, even when a command topic has no publisher yet.
"""

from __future__ import annotations

import os
import socket
from dataclasses import dataclass
from io import BytesIO
from urllib.parse import urlsplit
from xmlrpc.client import ServerProxy, Transport

from .._errors import AdapterError, AuthorityError


class _Transport(Transport):
    """Bound each RPC without changing rospy's process-wide socket settings."""

    def __init__(self, timeout):
        super().__init__()
        self.timeout = timeout

    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = self.timeout
        return connection


def _proxy(uri, timeout=1.0):
    if not isinstance(uri, str) or not uri.startswith("http://"):
        raise AdapterError("Expected an HTTP ROS 1 XML-RPC URI")
    try:
        return ServerProxy(uri, transport=_Transport(timeout))
    except ValueError as exc:
        raise AdapterError("Invalid ROS 1 XML-RPC URI") from exc


def _master_uri():
    return os.environ.get("ROS_MASTER_URI", "http://localhost:11311/")


def _call(proxy, method, *args):
    try:
        status, message, result = getattr(proxy, method)(*args)
    except Exception as exc:
        raise AdapterError(f"ROS 1 {method} failed: {exc}") from exc
    if status != 1:
        raise AdapterError(f"ROS 1 {method} failed: {message}")
    return result


def check_master(timeout=1.0):
    """Check reachability before rospy.init_node, which retries indefinitely."""
    with _proxy(_master_uri(), timeout) as master:
        pid = _call(master, "getPid", "/omo_probe")
        if type(pid) is not int or pid <= 0:
            raise AdapterError("Invalid ROS 1 master getPid response")


def _service_header(uri, caller, service):
    """TCPROS probe only. No service request body is sent."""
    try:
        from rosgraph.network import read_ros_handshake_header, write_ros_handshake_header

        address = urlsplit(uri)
        if address.scheme != "rosrpc" or not address.hostname or not address.port:
            raise ValueError("invalid service URI")
        with socket.create_connection((address.hostname, address.port), timeout=1.0) as stream:
            write_ros_handshake_header(stream, {
                "probe": "1", "callerid": caller, "service": service, "md5sum": "*",
            })
            return read_ros_handshake_header(stream, BytesIO(), 2048)
    except Exception as exc:
        raise AdapterError(f"ROS 1 service probe failed for {service}: {exc}") from exc


def _kind(wire_type, group):
    if not isinstance(wire_type, str) or wire_type.count("/") != 1:
        raise AdapterError(f"Invalid ROS 1 {group} type: {wire_type!r}")
    return wire_type.replace("/", f"/{group}/")


def _split_node(node):
    namespace, _, name = node.rpartition("/")
    return name, namespace or "/"


@dataclass(frozen=True)
class _Peer:
    node_name: str
    node_namespace: str
    topic_type: str
    ros_version = 1
    qos_profile = None  # ROS 1 has no discoverable DDS profile.


class Ros1Graph:
    """One master snapshot per check. Only connections survive a refresh."""

    ros_version = 1

    def __init__(self, rospy):
        self._graph_caller = rospy.get_name()
        self._graph_master = _proxy(_master_uri())
        self._graph_connections = {}
        self._graph_state = None
        self._graph_nodes = {}
        self._graph_types = {}

    def close_graph(self):
        self._graph_master("close")()
        for _, proxy in self._graph_connections.values():
            proxy("close")()
        self._graph_connections.clear()

    def refresh_graph(self):
        self._graph_state = None
        self._graph_nodes.clear()
        self._graph_types.clear()
        state = _call(self._graph_master, "getSystemState", self._graph_caller)
        try:
            pubs, subs, services = state
            self._graph_state = tuple(self._registrations_by_name(group) for group in (pubs, subs, services))
        except (TypeError, ValueError) as exc:
            raise AdapterError(f"Invalid ROS 1 getSystemState response: {exc}") from exc

    @staticmethod
    def _registrations_by_name(entries):
        table = {}
        for name, nodes in entries:
            if (not isinstance(name, str) or name in table or not isinstance(nodes, list)
                    or any(not isinstance(n, str) or not n.startswith("/") for n in nodes)):
                raise ValueError("malformed or duplicate registration")
            table[name] = nodes
        return table

    def _registrations(self):
        if self._graph_state is None:
            self.refresh_graph()
        return self._graph_state

    def get_node_names_and_namespaces(self):
        return sorted({_split_node(n) for table in self._registrations()
                       for names in table.values() for n in names})

    def _peer_proxy(self, node):
        if node not in self._graph_nodes:
            uri = _call(self._graph_master, "lookupNode", self._graph_caller, node)
            old = self._graph_connections.get(node)
            if old is None or old[0] != uri:
                if old is not None:
                    old[1]("close")()
                self._graph_connections[node] = (uri, _proxy(uri))
            self._graph_nodes[node] = self._graph_connections[node][1]
        return self._graph_nodes[node]

    def _peers(self, topic, nodes, method):
        peers = []
        for node in nodes:
            key = node, method
            if key not in self._graph_types:
                rows = _call(self._peer_proxy(node), method, self._graph_caller)
                try:
                    types = dict(rows)
                    if len(types) != len(rows):
                        raise ValueError("duplicate topic")
                    self._graph_types[key] = types
                except (TypeError, ValueError) as exc:
                    raise AdapterError(f"Invalid ROS 1 {method} response at {node}") from exc
            kind = self._graph_types[key].get(topic)
            if not kind:
                raise AdapterError(f"ROS 1 {method}: {node} no longer reports {topic}")
            # An AnyMsg recorder is visible but cannot satisfy a typed endpoint.
            kind = "*" if kind == "*" else _kind(kind, "msg")
            peers.append(_Peer(*_split_node(node), kind))
        return peers

    def get_publishers_info_by_topic(self, topic):
        return self._peers(topic, self._registrations()[0].get(topic, ()), "getPublications")

    def get_subscriptions_info_by_topic(self, topic):
        return self._peers(topic, self._registrations()[1].get(topic, ()), "getSubscriptions")

    def check_input(self, topic, publisher):
        # The actual TCPROS connection supplies the message type and caller
        # ID on each sample. The Master also sees incompatible extra writers.
        if self._registrations()[0].get(topic) != [publisher]:
            raise AdapterError(f"{topic}: missing, ambiguous or unexpected ROS 1 source")

    def check_writer(self, topic, receiver):
        publishers, subscribers, _ = self._registrations()
        if (publishers.get(topic) != [self._graph_caller]
                or subscribers.get(topic, ()).count(receiver) != 1):
            raise AuthorityError("joint_command: exclusive connection unavailable")

    def has_service(self, service):
        return bool(self._registrations()[2].get(service))

    def service_providers(self, service, *, md5sum=None):
        nodes = self._registrations()[2].get(service, ())
        if not nodes:
            return []
        if len(nodes) != 1:
            raise AdapterError(f"Ambiguous ROS 1 provider for {service}")
        uri = _call(self._graph_master, "lookupService", self._graph_caller, service)
        header = _service_header(uri, self._graph_caller, service)
        if ("error" in header or header.get("callerid") != nodes[0]
                or header.get("service", service) != service):
            raise AdapterError(f"ROS 1 service provider changed for {service}")
        if md5sum is not None and header.get("md5sum") != md5sum:
            raise AdapterError(f"ROS 1 service definition differs for {service}")
        return [(nodes[0], _kind(header.get("type"), "srv"))]

    def get_service_names_and_types_by_node(self, name, namespace, *, service=None):
        node = f"{namespace.rstrip('/')}/{name}"
        return [(key, [kind]) for key, names in self._registrations()[2].items()
                if node in names and (service is None or service == key)
                for _, kind in self.service_providers(key)]
