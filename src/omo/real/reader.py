"""Read-only ROS inspection and QoS shared with live subscriptions."""

from __future__ import annotations

import time

from .._errors import AdapterError, OmoError
from ..ros.bus import require_ros
from ..ros.native import NativeNode, open_node
from .graph import INPUTS, inspect_graph
from .quality import quality


def ros_qos(qos):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        depth=qos["depth"],
        reliability=ReliabilityPolicy[qos["reliability"].upper()],
        durability=DurabilityPolicy[qos["durability"].upper()],
    )


def _sample(node, rclpy, report, count, timeout):
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.utilities import get_message

    pairs = report["samples"] = []
    native = isinstance(node, NativeNode)
    subscriptions = {}
    pending = {}
    inputs = [ep for ep in report["endpoints"] if ep["direction"] == "read"]
    mapping = None
    if "vendor_map" in report:
        from .mapped_inputs import InputMap

        mapping = InputMap(inputs, report["vendor_map"])
    reception = {ep["role"]: [0, 0.0, 0.0] for ep in inputs}
    received = {}

    def receive(role):
        def on_message(message):
            if native:
                arrival, stamp, message, _ = node.latest(subscriptions[role])
            else:
                arrival = time.monotonic()
                stamp = node.get_clock().now().nanoseconds
            count, first, _ = reception[role]
            reception[role] = [count + 1, first if count else arrival, arrival]
            received[role] = stamp * 1e-9
            pending[role] = message
            if len(pending) == len(inputs):
                messages = {k: v if native else message_to_ordereddict(v) for k, v in pending.items()}
                if mapping:
                    sample, _, _ = mapping.snapshot(messages, received, receipt=report["receipt_clock"],
                                                    max_skew=report["freshness"]["max_skew_s"])
                else:
                    sample = {"received_s": received[role], "received_by_role_s": received.copy(), **messages}
                pairs.append(sample)
                pending.clear()

        return on_message

    # Reader callbacks cannot distinguish multiple publishers on one input.
    for ep in inputs:
        peers = ep["observed"]
        if (len(peers) != 1 or not ep["qos"] or peers[0]["type"] != ep["type"]
                or (ep["node"] is not None and ep["node"] != peers[0]["node"])
                or any(peers[0][key] != ep["qos"][key] for key in ("reliability", "durability"))):
            report["differences"].append(f"{ep['role']}: cannot bind reader")
            return
    if not mapping and len(inputs) != len(INPUTS):
        report["differences"].append("cannot sample without both input endpoints")
        return
    for ep in inputs:
        subscriptions[ep["role"]] = node.create_subscription(
            ep["type"] if native else get_message(ep["type"]), ep["name"], receive(ep["role"]), ros_qos(ep["qos"]),
        )
    deadline = time.monotonic() + timeout
    while len(pairs) < count:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            detail = ""
            if mapping:
                missing = [ep["name"] for ep in inputs if ep["role"] not in pending]
                detail = ", waiting for " + ", ".join(missing)
            report["differences"].append(f"sample timeout: received {len(pairs)} of {count} pairs{detail}")
            break
        if native:
            node.spin_once(timeout_sec=min(remaining, 0.1))
        else:
            rclpy.spin_once(node, timeout_sec=min(remaining, 0.1))
    if mapping:
        arrivals = [p["received_by_role_s"]["joint_state"] for p in pairs]
        reception["joint_state"] = [len(pairs), arrivals[0] if pairs else 0., arrivals[-1] if pairs else 0.]
    report["quality"] = quality(report, reception, report["freshness"])
    if mapping:
        report["quality"]["sources"] = {
            role: {"count": n, "hz": (n - 1) / (end - start) if end > start else None}
            for role, (n, start, end) in reception.items() if role in mapping.sources
        }
    report["differences"].extend(report["quality"]["issues"])


def read_ros(report: dict, *, timeout: float, samples: int) -> None:
    """Wait for discovery, snapshot endpoints, then optionally collect data pairs."""
    if not report["endpoints"]:
        return
    rclpy = require_ros()
    rclpy.init(args=[])
    try:
        node = open_node("omo_read_only") or rclpy.create_node(
            "omo_read_only", enable_rosout=False, start_parameter_services=False,
            use_global_arguments=False,
        )
        try:
            native = isinstance(node, NativeNode)
            if native and any(ep["direction"] == "call" for ep in report["endpoints"]):
                node.enable_services()
            until = time.monotonic() + timeout
            while (remaining := until - time.monotonic()) > 0:
                if native:
                    time.sleep(min(.1, remaining))
                else:
                    rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
            inspect_graph(node, report)
            if samples:
                _sample(node, rclpy, report, samples, timeout)
            report["captured_at"] = time.monotonic()
        finally:
            node.destroy_node()
    except OmoError:
        raise
    except Exception as error:
        raise AdapterError(f"ROS read-only inspection failed: {error}") from error
    finally:
        if rclpy.ok():
            rclpy.shutdown()
