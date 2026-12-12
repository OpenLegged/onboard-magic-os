"""The only live ROS boundary in this package. It can create two subscriptions."""

from __future__ import annotations

import time

from .._errors import AdapterError, OmoError
from ..ros.bus import require_ros
from .graph import INPUTS, inspect_graph
from .quality import quality


def _sample(node, rclpy, report, count, timeout):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.utilities import get_message

    pairs = report["samples"] = []
    pending = {}
    reception = {role: [0, 0.0, 0.0] for role in INPUTS}
    received = {}

    def receive(role):
        def on_message(message):
            arrival = time.monotonic()
            count, first, _ = reception[role]
            reception[role] = [count + 1, first if count else arrival, arrival]
            received[role] = node.get_clock().now().nanoseconds * 1e-9
            pending[role] = message
            if len(pending) == len(INPUTS):
                pairs.append({
                    "received_s": received[role],
                    "received_by_role_s": received.copy(),
                    **{k: message_to_ordereddict(v) for k, v in pending.items()},
                })
                pending.clear()

        return on_message

    inputs = [ep for ep in report["endpoints"] if ep["role"] in INPUTS]
    # Reader callbacks cannot distinguish multiple publishers on one input.
    for ep in inputs:
        peers = ep["observed"]
        if (len(peers) != 1 or not ep["qos"] or peers[0]["type"] != ep["type"]
                or (ep["node"] is not None and ep["node"] != peers[0]["node"])
                or any(peers[0][key] != ep["qos"][key] for key in ("reliability", "durability"))):
            report["differences"].append(f"{ep['role']}: cannot bind reader")
            return
    if len(inputs) != len(INPUTS):
        report["differences"].append("cannot sample without both input endpoints")
        return
    for ep in inputs:
        qos = ep["qos"]
        node.create_subscription(
            get_message(ep["type"]), ep["name"], receive(ep["role"]),
            QoSProfile(
                depth=qos["depth"],
                reliability=ReliabilityPolicy[qos["reliability"].upper()],
                durability=DurabilityPolicy[qos["durability"].upper()],
            ),
        )
    deadline = time.monotonic() + timeout
    while len(pairs) < count:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            report["differences"].append(f"sample timeout: received {len(pairs)} of {count} pairs")
            break
        rclpy.spin_once(node, timeout_sec=min(remaining, 0.1))
    report["quality"] = quality(report, reception, report["freshness"])
    report["differences"].extend(report["quality"]["issues"])


def read_ros(report: dict, *, timeout: float, samples: int) -> None:
    """Wait for discovery, snapshot endpoints, then optionally collect data pairs."""
    if not report["endpoints"]:
        return
    rclpy = require_ros()
    rclpy.init(args=[])
    try:
        node = rclpy.create_node(
            "omo_read_only", enable_rosout=False, start_parameter_services=False,
            use_global_arguments=False,
        )
        try:
            until = time.monotonic() + timeout
            while (remaining := until - time.monotonic()) > 0:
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
