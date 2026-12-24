"""Resolve expected ROS endpoints from YAML and compare them with a discovered graph."""

from __future__ import annotations

import re
from dataclasses import asdict, dataclass
from typing import Any

from .._errors import AdapterError
from ..adapter import Manifest
from ..contract import POSITION_PD

INPUTS = ("joint_state", "imu")
TOPICS = (*INPUTS, "joint_command")
_POLICIES = {"reliability": ("best_effort", "reliable"), "durability": ("volatile", "transient_local")}
_NAME = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")
_TYPE = re.compile(r"[A-Za-z][A-Za-z0-9_]*/(msg|srv)/[A-Z][A-Za-z0-9_]*")


@dataclass(frozen=True)
class Endpoint:
    role: str
    direction: str
    name: str
    type: str | None
    node: str | None
    qos: dict | None


def _endpoint(role, spec, qos, differences, *, discover_qos=False):
    service = role.startswith("services.")
    name_key, kind = ("service", "srv") if service else ("topic", "msg")
    direction = "call" if service else "read" if role in INPUTS or role.startswith("inputs.") else "write"
    path = f"io.{role}"
    if not isinstance(spec, dict):
        raise AdapterError(f"{path}: expected a mapping")
    name, type_name, node = spec.get(name_key), spec.get("type"), spec.get("node")
    if not isinstance(name, str) or not _NAME.fullmatch(name):
        raise AdapterError(f"{path}.{name_key}: expected an absolute ROS name")
    if type_name is None:
        differences.append(f"{path}.type: unknown")
    elif (not isinstance(type_name, str) or not (match := _TYPE.fullmatch(type_name))
          or match[1] != kind):
        raise AdapterError(f"{path}.type: expected package/{kind}/Type")
    if node is None:
        differences.append(f"{path}.node: unknown")
    elif not isinstance(node, str) or not _NAME.fullmatch(node):
        raise AdapterError(f"{path}.node: expected a fully qualified node name")
    if spec.get("direction", direction) != direction:
        raise AdapterError(f"{path}.direction: expected {direction}")
    if not service:
        if qos is None:
            if not discover_qos:
                differences.append(f"io.qos.{role}: unknown")
        elif (not isinstance(qos, dict)
              or any(key in qos and qos[key] not in policies for key, policies in _POLICIES.items())
              or type(qos.get("depth")) is not int or qos["depth"] < 1
              or set(qos) - {"reliability", "durability", "depth"}):
            raise AdapterError(f"io.qos.{role}: expected valid reliability, durability and positive integer depth")
    return Endpoint(role, direction, name, type_name, node, qos)


def describe(manifest: Manifest, *, joints_only=False) -> dict[str, Any]:
    """Offline view. Unknown fields stay visible, including on a partial profile."""
    doc = manifest.document
    io = doc["io"]
    differences = []
    endpoints = []
    bindings = {}
    shared_imu = {}
    roles = ("joint_state", "joint_command") if joints_only else (*manifest.input_roles, "joint_command")
    for role in roles:
        if role == "joint_state" and "inputs" in io:
            from .mapped_inputs import input_endpoints

            for key, spec in input_endpoints(io, joints_only or manifest.live_mode == "calibration").items():
                endpoints.append(_endpoint(key, spec, spec["qos"], differences,
                                           discover_qos=bool(manifest.live_mode)))
                bindings[key] = spec["bindings"]
                if "shared_imu" in spec:
                    shared_imu[key] = spec["shared_imu"]
            continue
        if role == "joint_command" and "outputs" in io:
            from .mapped_outputs import output_endpoints

            for key, spec in output_endpoints(io).items():
                endpoints.append(_endpoint(key, spec, spec.get("qos"), differences))
                if any("encoder" in part or "constants" in part for part in spec["bindings"].values()):
                    bindings[key] = spec["bindings"]
            continue
        if io[role] is None:
            if role == "joint_command" and manifest.control is not None:
                continue
            differences.append(f"io.{role}: unknown")
            continue
        qos = (io["qos"] or {}).get(role)
        endpoint = _endpoint(role, io[role], qos, differences,
                             discover_qos=bool(manifest.live_mode and role in INPUTS))
        # Validate both logical sources even when they share a single subscription.
        if role != "imu" or not shared_imu:
            endpoints.append(endpoint)
    services = {} if joints_only else io.get("services") or {}
    for key, spec in services.items():
        endpoints.append(_endpoint(f"services.{key}", spec, None, differences))
    if len({ep.name for ep in endpoints}) != len(endpoints):
        raise AdapterError("io: two roles name the same endpoint")
    endpoint_data = []
    for ep in endpoints:
        item = asdict(ep)
        if ep.role in INPUTS:
            item.update({k: io[ep.role].get(k) for k in ("fields", "units")})
        if ep.role in bindings:
            item["bindings"] = bindings[ep.role]
        if ep.role in shared_imu:
            item["shared_imu"] = shared_imu[ep.role]
        endpoint_data.append(item)
    uses_pd = "effort" in manifest.command_fields and POSITION_PD in manifest.controller_modes
    effort = manifest.effort_mode if uses_pd else None
    if uses_pd and "outputs" in io:
        sources = {key: spec.get("effort_mode", "feedforward") for key, spec in io["outputs"].items()
                   if "effort" in spec["fields"]}
        effort = next(iter(sources.values())) if len(set(sources.values())) == 1 else sources
    return {
        "adapter": doc["adapter"], "model": doc["robot"]["model"],
        "command_fields": list(manifest.command_fields),
        "effort_mode": effort,
        "pending": list(manifest.pending),
        "endpoints": endpoint_data,
        "receipt_clock": manifest.receipt_clock,
        **({"vendor_map": doc["joints"]["vendor_map"]} if "inputs" in io else {}),
        "graph_checked": False,
        "differences": differences,
        "output_enabled": False,
        "output_blocked": "read-only inspection; no hardware output or authority transfer",
    }


def _node_name(info) -> str:
    return f"{info.node_namespace.rstrip('/')}/{info.node_name}"


def _describe_peer(peer) -> dict:
    qos = peer.qos_profile
    if qos is None and getattr(peer, "ros_version", None) != 1:
        raise AdapterError("missing ROS 2 peer QoS profile")
    return {
        "node": _node_name(peer),
        "type": peer.topic_type,
        "reliability": qos.reliability.name.lower() if qos is not None else None,
        "durability": qos.durability.name.lower() if qos is not None else None,
        "depth": qos.depth if qos is not None else None,
    }


def inspect_graph(node, report: dict) -> None:
    """Use only ROS graph calls. Command topics are inspected in both directions."""
    differences = report["differences"]
    ros1 = getattr(node, "ros_version", None) == 1
    if ros1:
        node.refresh_graph()
    nodes = {}
    for name, namespace in node.get_node_names_and_namespaces():
        nodes[f"{namespace.rstrip('/')}/{name}"] = (name, namespace)
    for ep in report["endpoints"]:
        name, role, expected = ep["name"], ep["role"], ep["node"]
        if ep["direction"] == "call":
            ep["observed"] = []
            for full_name, node_id in nodes.items():
                if expected is None or expected == full_name:
                    # ROS 1 must probe the service header. Limit that query to
                    # the configured endpoint, never unrelated services.
                    options = {"service": name} if ros1 else {}
                    for service, types in node.get_service_names_and_types_by_node(*node_id, **options):
                        if service == name:
                            ep["observed"].extend({"node": full_name, "type": t} for t in types)
        else:
            publishers = node.get_publishers_info_by_topic(name)
            peers = publishers
            if ep["direction"] == "write":
                ep["writers"] = [_node_name(peer) for peer in publishers]
                if ep["writers"]:
                    differences.append(f"{role}: existing writer(s): {', '.join(ep['writers'])}")
                peers = node.get_subscriptions_info_by_topic(name)
            elif len(peers) > 1:
                differences.append(f"{role}: ambiguous source, {len(peers)} publishers")
            ep["observed"] = [_describe_peer(peer) for peer in peers]
        matching = [p for p in ep["observed"] if expected is None or expected == p["node"]]
        if not matching:
            differences.append(f"{role}: no {ep['direction']} peer {expected or '*'} on {name}")
        elif ep["direction"] == "write" and expected and len(matching) > 1:
            differences.append(f"{role}: ambiguous receiver, {len(matching)} subscriptions at {expected}")
        for peer in matching:
            if ep["type"] and ep["type"] != peer["type"]:
                differences.append(f"{role}: type {peer['type']} != {ep['type']}")
            if ep["qos"] and not ros1:
                # DDS discovery frequently returns depth 0 (unknown). Depth on
                # the local reader controls buffering, not endpoint matching.
                for key in ("reliability", "durability"):
                    if peer[key] not in _POLICIES[key]:
                        differences.append(f"{role}: unrecognized ROS QoS {key} {peer[key]}")
                    elif key in ep["qos"] and ep["qos"][key] != peer[key]:
                        differences.append(f"{role}: {key} {peer[key]} != {ep['qos'][key]}")
    report["graph_checked"] = True
