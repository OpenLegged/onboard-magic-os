"""Short-lived, read-only ROS queries for a paired editor. No project or output APIs."""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from contextlib import contextmanager
from pathlib import Path

from .. import _clock as time
from .._errors import AdapterError, OmoError
from ..adapter.config import draft_report
from ..ros.runtime import require_ros, ros_version
from .graph import _NAME, _POLICIES, _RESERVED, _TYPE, _describe_peer, inspect_graph
from .probe_fields import check_fields, schema
from .reader import message_types, ros_qos

_JOINTS = "sensor_msgs/msg/JointState"
_IMU = "sensor_msgs/msg/Imu"
_ACTIONS = {
    "graph": (set(), {"offset", "filter"}),
    "schema": ({"topic", "type"}, set()),
    "sample": ({"topic", "node", "type"}, set()),
    "check": ({"profile", "preset", "control_hz"}, set()),
    "inspect": ({"profile", "preset", "control_hz"}, set()),
}
_PAGE = 24
_MAX_REQUEST = 256 * 1024
_MAX_REPLY = 48 * 1024
_TIMEOUT = 12


def validate(query):
    if not isinstance(query, dict) or not isinstance(query.get("action"), str) or query["action"] not in _ACTIONS:
        raise AdapterError("Unsupported device probe action")
    required, optional = _ACTIONS[query["action"]]
    if not required <= query.keys() or query.keys() - required - optional - {"action"}:
        raise AdapterError("Invalid parameters for device probe")
    for key in ("topic", "node"):
        if key in query and (not isinstance(query[key], str) or len(query[key]) > 256
                             or not _NAME.fullmatch(query[key])):
            raise AdapterError(f"Expected an absolute ROS {key} name")
    if "node" in query and _RESERVED.intersection(query["node"].split("/")):
        raise AdapterError("Sampling requires a named ROS publisher")
    if "type" in query:
        kind = query["type"]
        if not isinstance(kind, str) or len(kind) > 200 or not _TYPE.fullmatch(kind) or "/msg/" not in kind:
            raise AdapterError("Expected package/msg/Type")
        if query["action"] == "sample" and kind not in (_JOINTS, _IMU):
            raise AdapterError("Only standard JointState and Imu may be sampled. Use schema for custom types.")
    if "profile" in query:
        if not isinstance(query["profile"], dict) or not isinstance(query["preset"], dict):
            raise AdapterError("Expected a draft Sim2Real mapping and robot preset")
        if type(query["control_hz"]) is not int or query["control_hz"] <= 0:
            raise AdapterError("Expected a positive integer control_hz")
    if type(query.get("offset", 0)) is not int or not 0 <= query.get("offset", 0) <= 100000:
        raise AdapterError("Invalid graph offset")
    match = query.get("filter", "")
    if not isinstance(match, str) or len(match) > 100 or not match.isprintable():
        raise AdapterError("Invalid topic filter")


def run_probe(query, *, env, device, version):
    """Use the physical ROS environment, separate from the service's loopback context."""
    validate(query)
    if query["action"] != "check" and version not in (1, 2):
        raise AdapterError("Live discovery requires ROS 1 or ROS 2 on this OMO service")
    data = json.dumps({"query": query, "device": device, "version": version}, allow_nan=False).encode()
    if len(data) > _MAX_REQUEST:
        raise AdapterError("Device probe request exceeds 256 KiB")
    try:
        result = subprocess.run(
            [sys.executable, "-m", "omo.real.probe"], input=data, env=env,
            cwd=Path(__file__).resolve().parents[2], timeout=_TIMEOUT,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise AdapterError("ROS inspection timed out. Check the device ROS environment.") from exc
    if result.returncode or len(result.stdout) > _MAX_REPLY:
        raise AdapterError("OMO read-only probe failed or exceeded the response limit")
    try:
        reply = json.loads(result.stdout)
    except ValueError as exc:
        raise AdapterError("Invalid read-only probe response") from exc
    if not isinstance(reply, dict):
        raise AdapterError("Invalid read-only probe response")
    if "error" in reply:
        raise AdapterError(reply["error"])
    if reply.get("output_enabled") is not False or reply.get("action") != query["action"]:
        raise AdapterError("Unexpected read-only probe response")
    return reply


@contextmanager
def _reader(version, *, sampling=False):
    """Never initialize simulation, a controller, lifecycle steps, or command publishers."""
    ros = require_ros()
    if ros_version() != version:
        raise AdapterError("ROS environment differs from the connected service")
    name = f"omo_read_only_{os.getpid()}"
    if version == 1 and not sampling:
        # Query the master directly. No node, subscriber or parameter registration.
        from ..ros.ros1_graph import Ros1Graph

        graph = Ros1Graph("/" + name)
        try:
            yield graph, None
        finally:
            graph.close_graph()
    elif version == 1:
        from ..ros.ros1 import Ros1Node, shutdown_ros1

        try:
            node = Ros1Node(name)
            try:
                node.refresh_graph()
                yield node, node.spin_once
            finally:
                node.destroy_node()
        finally:
            shutdown_ros1()
    else:
        ros.init(args=[])
        try:
            node = ros.create_node(name, enable_rosout=False, start_parameter_services=False,
                                   use_global_arguments=False)
            try:
                def spin(*, timeout_sec):
                    ros.spin_once(node, timeout_sec=timeout_sec)

                until = time.monotonic() + 1.0
                while (left := until - time.monotonic()) > 0:
                    spin(timeout_sec=min(0.1, left))
                yield node, spin
            finally:
                node.destroy_node()
        finally:
            if ros.ok():
                ros.shutdown()


def _graph(node, query):
    if getattr(node, "ros_version", None) == 1:
        names = node.topic_names()
        own = None
    else:
        names = {name for name, _ in node.get_topic_names_and_types()}
        own = node.get_fully_qualified_name()
    nodes = sorted(f"{ns.rstrip('/')}/{name}" for name, ns in node.get_node_names_and_namespaces()
                   if f"{ns.rstrip('/')}/{name}" != own)
    match = query.get("filter", "").lower()
    topics = sorted(name for name in names if match in name.lower())
    offset = query.get("offset", 0)
    rows = []
    for topic in topics[offset:offset + _PAGE]:
        try:
            rows.append({
                "topic": topic,
                "publishers": [_describe_peer(p) for p in node.get_publishers_info_by_topic(topic)],
                "subscribers": [_describe_peer(p) for p in node.get_subscriptions_info_by_topic(topic)],
            })
        except RuntimeError:
            # A stale ROS 1 peer must not hide unrelated drivers, or look like zero publishers.
            rows.append({"topic": topic, "error": "Cannot resolve peers. Refresh the ROS graph."})
    report = {"nodes": nodes[offset:offset + _PAGE], "node_count": len(nodes),
              "topics": rows, "topic_count": len(topics), "offset": offset}
    if offset + _PAGE < max(len(topics), len(nodes)):
        report["next_offset"] = offset + _PAGE
    return report


def _schema(node, query):
    topic, kind = query["topic"], query["type"]
    peers = [*node.get_publishers_info_by_topic(topic), *node.get_subscriptions_info_by_topic(topic)]
    if not any(p.topic_type == kind for p in peers):
        raise AdapterError("Message type is not currently advertised on this topic")
    ros1 = getattr(node, "ros_version", None) == 1
    get_message, _ = message_types(ros1)
    return {"topic": topic, "type": kind, **schema(get_message, kind, ros1)}


def _source(node, query):
    peers = node.get_publishers_info_by_topic(query["topic"])
    if len(peers) != 1:
        raise AdapterError(f"Expected exactly one publisher, found {len(peers)}")
    peer = _describe_peer(peers[0])
    if any(peer[k] != query[k] for k in ("node", "type")):
        raise AdapterError("Publisher node or message type changed. Discover the graph again.")
    return peer


def _measurement(message, kind):
    """Select only the feedback fields understood by the adapter. Never return raw payloads."""
    issues = []
    if kind == _JOINTS:
        names = list(message.name)
        if len(names) > 256 or any(not isinstance(n, str) or len(n) > 128 for n in names):
            raise AdapterError("JointState exceeds the name or joint count limit")
        if not names or len(set(names)) != len(names) or not all(n.strip() for n in names):
            issues.append("JointState needs unique, nonempty names")
        values = {"name": names}
        for key in ("position", "velocity", "effort"):
            column = getattr(message, key)
            if len(column) > 256:
                raise AdapterError(f"JointState.{key} exceeds the joint count limit")
            if len(column) != len(names):
                issues.append(f"{key}: {len(column)} values for {len(names)} names")
            values[key] = list(column)
    else:
        values = {}
        for key in ("orientation", "angular_velocity", "linear_acceleration"):
            vector = getattr(message, key)
            axes = "wxyz" if key == "orientation" else "xyz"
            values[key] = {axis: getattr(vector, axis) for axis in axes}
            if getattr(message, key + "_covariance")[0] == -1:
                issues.append(f"{key}: unavailable according to covariance")
        if not math.isclose(sum(v * v for v in values["orientation"].values()), 1, abs_tol=0.02):
            issues.append("orientation: not a unit quaternion")
    # Check every frame, even when a later one replaces it in the summary.
    try:
        json.dumps(values, allow_nan=False)
    except (ValueError, TypeError) as exc:
        raise AdapterError("Invalid or non-finite feedback") from exc
    return values, issues


def _sample(node, spin, query):
    ros1 = getattr(node, "ros_version", None) == 1
    kind = query["type"]
    peer = _source(node, query)
    qos = {"depth": 1, "durability": "volatile"}
    if not ros1:
        for key, options in _POLICIES.items():
            if peer[key] not in options:
                raise AdapterError(f"Unresolved ROS QoS {key}")
            qos[key] = peer[key]
        # Do not present historical transient-local samples as new measurements.
        qos["durability"] = "volatile"
    get_message, _ = message_types(ros1)
    samples = []

    def receive(message):
        if ros1:
            node.reception(message, {**query, "name": query["topic"], "qos": qos})
        samples.append((time.monotonic(), *_measurement(message, kind)))

    node.create_subscription(get_message(kind), query["topic"], receive, ros_qos(qos, ros1=ros1))
    until = time.monotonic() + 2.0
    while len(samples) < 5 and (left := until - time.monotonic()) > 0:
        spin(timeout_sec=min(left, 0.1))
    if not samples:
        raise AdapterError("No feedback arrived within 2 seconds")
    if ros1:
        node.refresh_graph()
    if _source(node, query) != peer:
        raise AdapterError("Publisher changed while sampling")
    elapsed = samples[-1][0] - samples[0][0]
    issues = list(dict.fromkeys(problem for _, _, row in samples for problem in row))
    if kind == _JOINTS and any(s[1]["name"] != samples[0][1]["name"] for s in samples):
        issues.append("JointState names or order changed during sampling")
    return {"topic": query["topic"], "publisher": peer, "count": len(samples),
            "received_hz": (len(samples) - 1) / elapsed if elapsed > 0 else None,
            "latest": samples[-1][1], "issues": issues}


def probe(query, device, version):
    validate(query)
    action = query["action"]
    if action in ("check", "inspect"):
        profile = query["profile"]
        report = draft_report(profile, query["preset"], query["control_hz"])
        if action == "inspect":
            with _reader(version) as (node, _):
                inspect_graph(node, report)
                get_message, _ = message_types(version == 1)
                check_fields(profile, report, get_message, version == 1)
        calibration = profile.get("calibration")
        if calibration and calibration.get("device_id") != device:
            report["differences"].append("calibration.device_id does not match the connected device")
        result = {key: report[key] for key in ("ready", "pending", "graph_checked", "differences")}
        result["scope"] = "draft_io_without_model"
        result["endpoints"] = [
            {k: e[k] for k in ("role", "direction", "node", "source", "name", "type", "observed", "writers") if k in e}
            for e in report["endpoints"]
        ]
    else:
        with _reader(version, sampling=action == "sample") as (node, spin):
            if action == "graph":
                result = _graph(node, query)
            elif action == "schema":
                result = _schema(node, query)
            else:
                result = _sample(node, spin, query)
    return {"action": action, "output_enabled": False, "captured_at": time.time(), **result}


def main():
    try:
        args = json.load(sys.stdin)
        result = probe(**args)
        text = json.dumps(result, allow_nan=False)
        if len(text) > _MAX_REPLY:
            raise AdapterError("Probe result exceeds 48 KiB. Narrow the topic filter or simplify the draft.")
    except (OmoError, ValueError, TypeError, KeyError, OverflowError, RecursionError) as exc:
        message = str(exc)[:1000]
        if "://" in message or message.startswith(("ROS 1 ", "Cannot load the installed ROS")):
            message = "ROS discovery failed. Check the device middleware and running drivers."
        text = json.dumps({"error": message})
    except Exception as exc:
        # Do not expose tracebacks, environment paths or ROS transport details to the model.
        text = json.dumps({"error": f"ROS probe failed ({type(exc).__name__}). Check ROS and installed message definitions."})
    print(text, end="")


if __name__ == "__main__":
    main()
