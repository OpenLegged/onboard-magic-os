"""Read-only ROS inspection and QoS shared with live subscriptions."""

from __future__ import annotations

from .. import _clock as time
from .._errors import AdapterError, OmoError
from ..ros.bus import require_ros
from ..ros.native import NativeNode, open_node
from ..ros.runtime import include_system_packages, ros_version
from .graph import _POLICIES, INPUTS, inspect_graph, matches_source
from .quality import quality


def ros_qos(qos, *, ros1=False):
    if ros1:
        return qos
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        depth=qos["depth"],
        reliability=ReliabilityPolicy[qos["reliability"].upper()],
        durability=DurabilityPolicy[qos["durability"].upper()],
    )


def message_types(ros1):
    if ros1:
        from ..ros.ros1_fields import get_message, message_to_dict

        return get_message, message_to_dict
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.utilities import get_message

    return get_message, message_to_ordereddict


def _sample(node, ros, report, count, timeout):
    ros1 = getattr(node, "ros_version", None) == 1
    get_message, convert = message_types(ros1)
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
    progress = {}

    def receive(endpoint):
        role = endpoint["role"]
        if ros1:
            # Even a partial inspection profile must stay bound to the
            # one publisher seen at discovery throughout the capture.
            endpoint = {**endpoint, "node": endpoint["observed"][0]["node"]}

        def on_message(message):
            if native:
                arrival, stamp, message, _ = node.latest(subscriptions[role])
            elif ros1:
                arrival, stamp = node.reception(message, endpoint)
            else:
                arrival = time.monotonic()
                stamp = node.get_clock().now().nanoseconds
            count, first, _ = reception[role]
            reception[role] = [count + 1, first if count else arrival, arrival]
            received[role] = arrival if report.get("receipt_clock") else stamp * 1e-9
            pending[role] = message
            if len(pending) == len(inputs):
                messages = {k: v if native else convert(v) for k, v in pending.items()}
                if mapping:
                    sample, _, markers = mapping.snapshot(messages, received, receipt=report["receipt_clock"],
                                                          previous=progress)
                    if any(stamp <= progress.get(key, 0) for key, stamp in markers.items()):
                        raise AdapterError("repeated or out-of-order mapped stamp")
                    progress.update(markers)
                else:
                    sample = {"received_s": received[role], "received_by_role_s": received.copy(), **messages}
                pairs.append(sample)
                pending.clear()

        return on_message

    # Reader callbacks cannot distinguish multiple publishers on one input.
    for ep in inputs:
        peers = ep["observed"]
        if (len(peers) != 1 or not ep["qos"] or peers[0]["type"] != ep["type"]
                or not matches_source(ep, peers[0]) or (ros1 and ep.get("source"))
                or (not ros1 and any(peers[0][k] not in values or ep["qos"].get(k, peers[0][k]) != peers[0][k]
                                     for k, values in _POLICIES.items()))):
            report["differences"].append(f"{ep['role']}: cannot bind reader")
            return
    if not mapping and len(inputs) != len(INPUTS):
        report["differences"].append("cannot sample without both input endpoints")
        return
    for ep in inputs:
        subscriptions[ep["role"]] = node.create_subscription(
            ep["type"] if native else get_message(ep["type"]), ep["name"], receive(ep),
            ros_qos({**{k: ep["observed"][0][k] for k in ("reliability", "durability")},
                     **ep["qos"]}, ros1=ros1),
        )
        if native and ros1:
            node.bind_input(subscriptions[ep["role"]], ep, ep["observed"][0]["node"])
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
        if native or ros1:
            node.spin_once(timeout_sec=min(remaining, 0.1))
        else:
            ros.spin_once(node, timeout_sec=min(remaining, 0.1))
    if mapping:
        arrivals = [p["received_by_role_s"]["joint_state"] for p in pairs]
        reception["joint_state"] = [len(pairs), arrivals[0] if pairs else 0., arrivals[-1] if pairs else 0.]
        if mapping.imu_source is not None:
            reception["imu"] = reception[mapping.imu_source]
    report["quality"] = quality(report, reception)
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
    include_system_packages()
    ros = require_ros()
    ros1 = ros_version() == 1
    if not ros1:
        ros.init(args=[])
    try:
        if ros1:
            from ..ros.ros1_native import open_ros1_node

            node = open_ros1_node("omo_read_only")
        else:
            node = open_node("omo_read_only") or ros.create_node(
                "omo_read_only", enable_rosout=False, start_parameter_services=False,
                use_global_arguments=False,
            )
        try:
            native = isinstance(node, NativeNode)
            if native and any(ep["direction"] == "call" for ep in report["endpoints"]):
                node.enable_services()
            until = time.monotonic() + timeout
            # ROS 1 queries its Master directly, without DDS discovery.
            while not ros1 and (remaining := until - time.monotonic()) > 0:
                if native:
                    time.sleep(min(.1, remaining))
                else:
                    ros.spin_once(node, timeout_sec=min(0.1, remaining))
            inspect_graph(node, report)
            if samples:
                _sample(node, ros, report, samples, timeout)
            report["captured_at"] = time.monotonic()
        finally:
            node.destroy_node()
    except OmoError:
        raise
    except Exception as error:
        raise AdapterError(f"ROS read-only inspection failed: {error}") from error
    finally:
        if not ros1 and ros.ok():
            ros.shutdown()
