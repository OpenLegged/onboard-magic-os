"""Bounded ROS 1 graph queries for the shared inspection and live port checks.

The master lists node names, but its topic type cache is not authoritative for
individual subscriptions, and it does not store service types. Resolve those
at the peer, even when a command topic has no publisher yet.
"""

from __future__ import annotations

import math
import os
import socket
import threading
from dataclasses import dataclass
from io import BytesIO
from urllib.parse import urlsplit
from xmlrpc.client import ServerProxy, Transport

from botlab._compat import zip

from .. import _clock as time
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


def _result(method, response):
    status, message, result = response
    if status != 1:
        raise AdapterError(f"ROS 1 {method} failed: {message}")
    return result


def _call(proxy, method, *args):
    try:
        response = getattr(proxy, method)(*args)
    except Exception as exc:
        raise AdapterError(f"ROS 1 {method} failed: {exc}") from exc
    return _result(method, response)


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

    def __init__(self, rospy, *, master_uri=None, timeout=1.0):
        self._graph_caller = rospy if isinstance(rospy, str) else rospy.get_name()
        self._graph_uri = master_uri or _master_uri()
        self._graph_master = _proxy(self._graph_uri, timeout)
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
        self._set_registrations(state)

    def _set_registrations(self, state):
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

    def watch(self, inputs, command, *, max_age, on_valid=None, on_error=None):
        """Verify registrations before arming, then refresh off the control thread."""
        return _GraphWatch(self, inputs, command, max_age, on_valid, on_error)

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


class _GraphWatch:
    """A failed or expired graph check is terminal for this control session.

    The initial peer inspection and TCPROS check types. During streaming the
    Master confirms registrations and node identities in one XML-RPC round trip.
    The watchdog owns a separate proxy, never shared with service discovery.
    """

    def __init__(self, node, inputs, command, max_age, on_valid, on_error):
        if type(max_age) not in (int, float) or not math.isfinite(max_age) or max_age <= 0:
            raise AdapterError("ROS 1 graph max_age must be positive and finite")
        self._max_age = max_age
        self._period = min(.05, max_age / 3)
        self._on_valid, self._on_error = on_valid, on_error
        self._until = math.inf
        self._error = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._inputs = tuple((ep["name"], ep["node"]) for ep in inputs.values())
        self._command = (command["name"], command["node"]) if command else None
        self._caller = node._graph_caller
        nodes = {name for _, name in self._inputs}
        nodes.add(self._caller)
        if self._command:
            nodes.add(self._command[1])
        if not all(isinstance(n, str) and n.startswith("/") for n in nodes):
            raise AdapterError("ROS 1 watcher requires fully qualified node names")
        self._nodes = sorted(nodes)
        # Pin peer URIs from the typed discovery, and our own on first check.
        self._uris = {n: node._graph_connections[n][0] for n in self._nodes if n in node._graph_connections}
        self._calls = [{"methodName": "getSystemState", "params": [self._caller]}]
        self._calls.extend({"methodName": "lookupNode", "params": [self._caller, n]} for n in self._nodes)
        self._graph = Ros1Graph(self._caller, master_uri=node._graph_uri, timeout=min(.25, max_age))
        self._thread = threading.Thread(target=self._run, daemon=True, name="omo-ros1-graph")
        try:
            self._refresh()
            self._thread.start()
        except BaseException as exc:
            self._graph.close_graph()
            self._revoke(exc)
            raise

    def _verify(self):
        graph = self._graph
        try:
            results = graph._graph_master.system.multicall(self._calls)
            if len(results) != len(self._calls):
                raise ValueError("incomplete Master response")
            state = _result("getSystemState", results[0][0])
            uris = [_result("lookupNode", row[0]) for row in results[1:]]
        except Exception as exc:
            raise AdapterError(f"ROS 1 graph query failed: {exc}") from exc
        graph._set_registrations(state)
        for topic, source in self._inputs:
            graph.check_input(topic, source)
            if graph._registrations()[1].get(topic, ()).count(self._caller) != 1:
                raise AdapterError(f"{topic}: lost ROS 1 subscription at {self._caller}")
        if self._command:
            graph.check_writer(*self._command)
        for node, uri in zip(self._nodes, uris, strict=True):
            if (not isinstance(uri, str) or not uri.startswith("http://")
                    or self._uris.setdefault(node, uri) != uri):
                raise AuthorityError(f"ROS 1 node identity changed: {node}")

    def _refresh(self):
        # Start the deadline before the RPC. A slow answer cannot extend a
        # stale graph snapshot, even if no Python control tick ran meanwhile.
        until = time.monotonic() + self._max_age
        self._verify()
        with self._lock:
            if self._stop.is_set():
                return
            if time.monotonic() >= min(until, self._until):
                raise self._expired()
            if self._on_valid:
                self._on_valid(until)
            self._until = until

    def _expired(self):
        return AuthorityError(f"ROS 1 graph expired (max_age={self._max_age:g}s)")

    def _revoke(self, exc):
        # Called with the state lock held, or before the thread starts.
        if not self._stop.is_set():
            self._error = str(exc)
            self._stop.set()
            if self._on_error:
                self._on_error()

    def _run(self):
        try:
            while not self._stop.wait(self._period):
                self._refresh()
        except Exception as exc:
            with self._lock:
                self._revoke(exc)
        finally:
            self._graph.close_graph()

    def check(self):
        """Fast path. Never wait for the Master, even during disconnection."""
        with self._lock:
            if time.monotonic() >= self._until:
                self._revoke(self._expired())
            if self._stop.is_set():
                raise AuthorityError(self._error or "ROS 1 graph watch closed")

    def close(self):
        with self._lock:
            self._stop.set()
        # A pending TCP call may still be timing out. The worker closes its
        # own proxy and can no longer notify native code once stop is set.
        self._thread.join(timeout=.01)
