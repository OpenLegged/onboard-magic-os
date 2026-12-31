"""Supervised ROS hardware port in the board's per-run process."""

from __future__ import annotations

import math
import os
import re
import threading
from collections.abc import Sequence
from dataclasses import dataclass
from functools import partial
from pathlib import Path

from botlab.compat import zip

from .. import _clock as time
from .._errors import AdapterError, AuthorityError, OmoError
from ..adapter import Manifest
from ..contract import CONTROL, IDLE, POSITION_PD, STOP, InputStatus, RobotState
from ..ros.bus import require_ros
from ..ros.endpoints import RosEndpoints
from ..ros.native import Publisher, open_node
from ..ros.runtime import _available_ros, include_system_packages, ros_version
from .commands import CommandEncoder, _check_paths, _command_mapping
from .freshness import InputTimes
from .graph import (
    INPUTS,
    _describe_peer,
    _node_name,
    describe,
    inspect_graph,
    matches_source,
)
from .mapped_inputs import InputMap
from .reader import message_types, ros_qos
from .ros_fields import make_command_builder, make_state_reader
from .samples import LiveMapping, LiveSample, _field, _imu, _joints, _timestamp, sample_times
from .supervisor import Health, Supervisor
from .timing import deadline_error

_HEALTH = ("device_ok", "manual_takeover")
_STATUS = (*_HEALTH, "stopped")
_NO_VALUES = object()


def _runtime_loads_ros():
    """Whether this interpreter already loads the selected ROS runtime.

    Run processes inherit this environment, so sourcing a setup script for them
    would only repeat it. The runtime is imported to find out: ROS_DISTRO alone
    names an installation without saying what this interpreter can load.
    """
    include_system_packages()
    try:
        return _available_ros() is not None
    except OmoError:
        return False  # A broken installation keeps the setup attempt and its report.


def ros_command(argv):
    """Only source the board's ROS installation. Projects cannot name a script."""
    if _runtime_loads_ros():
        return argv
    setup = os.environ.get("OMO_ROS_SETUP")
    if not setup:
        distro = os.environ.get("ROS_DISTRO")
        if distro and re.fullmatch("[a-z][a-z0-9_]*", distro):
            setup = f"/opt/ros/{distro}/setup.bash"
        else:
            candidates = list(Path("/opt/ros").glob("*/setup.bash"))
            if len(candidates) != 1:
                return argv  # ROS may already be visible in the current environment.
            setup = str(candidates[0])
    if not Path(setup).is_absolute() or not Path(setup).is_file():
        raise AdapterError("Expected the board's absolute OMO_ROS_SETUP path")
    return ["/bin/bash", "--noprofile", "--norc", "-c",
            'setup="$1"; shift; omo_args=("$@"); set --; source "$setup" >&2 || exit 1; exec "${omo_args[@]}"',
            "omo-ros", setup, *argv]


def _positive(obj, path):
    value = obj.get(path.rsplit(".", 1)[1])
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise AdapterError(f"{path}: expected a positive duration or rate")


def require_output(manifest: Manifest, device_id: str, *, calibration=False) -> Manifest:
    """Resolve one operation without modifying the project or inventing hardware feedback."""
    manifest = manifest.for_live(device_id, calibration=calibration)
    doc = manifest.document
    io = doc["io"]
    pending = manifest.output_pending
    if pending:
        raise AdapterError("device profile still pending: " + ", ".join(pending))
    fields = (io.get("joint_state") or {}).get("fields") or {}
    if not device_id or (not manifest.permits_sensor_coordinates(device_id)
                         and (not manifest.calibration or manifest.calibration["device_id"] != device_id)):
        raise AdapterError("calibration.device_id does not match the device")
    if not manifest.lifecycle:
        raise AdapterError("lifecycle: missing project startup and shutdown plan")
    for key in ("control_hz", "command_hz"):
        _positive(io["rates"], f"io.rates.{key}")
    protection = manifest.required_protection
    for key in manifest.unverified_protection:
        raise AdapterError(f"protection.{key}.verified: missing field verification")
    watchdog = protection.get("sender_watchdog") or {}
    for key in ("ttl_s", "health_s", "target_timeout_s"):
        if key in watchdog:
            _positive(watchdog, f"protection.sender_watchdog.{key}")
    if manifest.lifecycle.damping:
        from .damping import validate_damping
        validate_damping(manifest)
    if not manifest.receipt_clock and any(io["clocks"].get(role) != "ros" for role in manifest.input_roles):
        raise AdapterError("io.clocks: expected a common ROS clock or null for local receipt time")
    if not set(manifest.input_roles).issubset(doc["capabilities"]["sensors"] or ()):
        raise AdapterError("missing required sensor capability: " + ", ".join(manifest.input_roles))
    issues = describe(manifest)["differences"]
    if issues:
        raise AdapterError("; ".join(issues))
    if io["qos"]["joint_command"]["durability"] != "volatile":
        raise AdapterError("io.qos.joint_command.durability: command history must be volatile")
    _check_paths(fields[k] for k in _HEALTH if k in fields)
    try:
        _command_mapping(doc)
    except (KeyError, TypeError) as exc:
        raise AdapterError(f"io.joint_command: invalid fields or units: {exc}") from exc
    if calibration:
        from .sine import calibration_gains, calibration_velocity_limits
        calibration_gains(manifest)
        calibration_velocity_limits(manifest)
    return manifest


@dataclass(frozen=True)
class Reading:
    state: RobotState
    calibrated: bool
    warnings: tuple[str, ...]
    available: bool = True
    joint_coordinates: str = "sensor"


def _discover_publishers(node, topic, deadline):
    """Startup only. DDS can discover a writer before ROS resolves its node."""
    while True:
        if getattr(node, "ros_version", None) == 1:
            node.refresh_graph()
        peers = node.get_publishers_info_by_topic(topic)
        if len(peers) > 1:
            return peers  # Let _match reject ambiguous sources immediately.
        if peers:
            peer = peers[0]
            if (peer.node_name not in ("", "_NODE_NAME_UNKNOWN_")
                    and peer.node_namespace not in ("", "_NODE_NAMESPACE_UNKNOWN_")):
                return peers
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            if peers:
                raise AdapterError(f"{topic}: timed out resolving ROS publisher node")
            return peers
        time.sleep(min(.04, remaining))


def _binding(peer, qos):
    gid = getattr(peer, "endpoint_gid", None)
    # rclpy exposes the graph GID as a sequence of octets, native as bytes.
    if isinstance(gid, Sequence) and not isinstance(gid, bytes):
        try:
            gid = bytes(gid)
        except (TypeError, ValueError, OverflowError) as exc:
            raise AdapterError("invalid DDS endpoint identity") from exc
    if not isinstance(gid, bytes) or len(gid) not in (16, 24) or not any(gid[:16]):
        raise AdapterError("missing DDS endpoint identity")
    return {"gid": gid.hex(), "reliability": qos["reliability"], "durability": qos["durability"]}


def _match(endpoint, peers):
    if endpoint["direction"] == "write" and not endpoint.get("source"):
        # A recorder or topic echo is not a second controller. Only the
        # configured driver can satisfy the command subscription.
        peers = [peer for peer in peers if _node_name(peer) == endpoint["node"]]
    if len(peers) != 1:
        raise AdapterError(f"{endpoint['name']}: expected exactly one ROS peer, got {len(peers)}")
    peer = _describe_peer(peers[0])
    if not matches_source(endpoint, peer):
        raise AdapterError(f"{endpoint['name']}: node differs from sim2real.yaml "
                           f"(expected {endpoint.get('source') or endpoint['node']}, "
                           f"observed {peer.get('source') or peer['node']})")
    if endpoint["type"] != peer["type"]:
        raise AdapterError(f"{endpoint['name']}: type differs from sim2real.yaml "
                           f"(expected {endpoint['type']}, observed {peer['type']})")
    if getattr(peers[0], "ros_version", None) == 1:
        # TCPROS has no DDS compatibility negotiation. Only the queue depth
        # is needed for an input with no requested subscription settings.
        return endpoint["qos"] or {"depth": 1}
    qos = {key: peer[key] for key in ("reliability", "durability")}
    if (qos["reliability"] not in ("reliable", "best_effort")
            or qos["durability"] not in ("volatile", "transient_local")):
        raise AdapterError(f"{endpoint['name']}: unrecognized ROS QoS")
    if endpoint["qos"] and any(k in endpoint["qos"] and endpoint["qos"][k] != v for k, v in qos.items()):
        raise AdapterError(f"{endpoint['name']}: QoS differs from sim2real.yaml")
    if "_binding" in endpoint and _binding(peers[0], qos) != endpoint["_binding"]:
        raise AdapterError(f"{endpoint['name']}: DDS endpoint changed")
    return {**qos, "depth": 1, **(endpoint["qos"] or {})}


class _Publishers:
    """Validate and construct every message before the first ROS write."""

    def __init__(self, publishers, builders):
        self.publishers, self.builders = publishers, builders

    def prepare(self, values):
        if not isinstance(values, dict) or values.keys() != self.publishers.keys():
            raise AdapterError("mapped outputs do not match the configured topics")
        return tuple((pub, self.builders[key](values[key])) for key, pub in self.publishers.items())

    def publish(self, prepared, recheck):
        # A blocked middleware write can consume the remaining time budget.
        for sent, (publisher, message) in enumerate(prepared):
            try:
                if sent:
                    recheck()
                publisher.publish(message)
            except Exception as exc:
                raise AuthorityError(f"mapped command interrupted after {sent}/{len(prepared)} "
                                     f"publish calls: {exc}") from exc


class RosPort:
    """One receiver per input, one latest sample each. Only the sender can write."""

    def __init__(self, manifest, device_id, *, output=False, damping_only=False, timeout=5.0):
        if damping_only:
            from .damping import require_damping
            require_damping(manifest, device_id)
        elif output:
            manifest = require_output(manifest, device_id, calibration=manifest.live_mode == "calibration")
        self.manifest, self.device_id = manifest, device_id
        self.dds_peers = {}
        self._corrections = manifest.corrections_for(device_id)
        self.io = manifest.document["io"]
        self.output, self.timeout = output or damping_only, timeout
        self.publish_attempted = False
        self.damping_only = damping_only
        self.endpoints = {e["role"]: e for e in describe(manifest, joints_only=damping_only)["endpoints"]}
        layout = manifest.document["joints"]
        self._mapped = self._joint_map = None
        self._physical = None
        self._progress = {}
        if "inputs" in self.io:
            self._mapped = InputMap(self.endpoints.values(), layout["vendor_map"])
            self._joint_map = InputMap(describe(manifest, joints_only=True)["endpoints"],
                                       layout["vendor_map"])
        self._shared_imu = self._mapped.imu_source if self._mapped else None
        if (("joint_state" not in self.endpoints and not self._mapped) or not layout["vendor_map"]
                or not layout["canonical_order"] or layout["state_space"] != "joint"
                or layout["transmission_plugin"] != "identity"):
            raise AdapterError("missing joint_state or joint-space identity mapping")
        self.warnings = []
        self._condition = threading.Condition()
        self._latest = {}
        self._accepted = {}
        self._topic_receipts = ()
        self._mapped_times = self._paired_times = ()
        self.input_times = None
        self._paired = self._stream = None
        self.last_stream_sequence = 0
        self._mapping = None
        self._closing = threading.Event()
        self._failure = None
        self._node = self._thread = self._transport = None
        self._ros1 = False
        self._watch = None
        self._publisher = self._guard = None
        self._inspected = False

    def __enter__(self):
        include_system_packages()
        self._ros = require_ros()
        self._ros1 = ros_version() == 1
        get_message, self._convert = message_types(self._ros1)
        if not self._ros1:
            from rclpy.signals import SignalHandlerOptions

            self._ros.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        try:
            name = f"omo_live_{os.getpid()}"
            if self._ros1:
                from ..ros.ros1_native import open_ros1_node

                node = self._node = open_ros1_node(name)
            else:
                bare_dds = any(ep.get("source") for ep in self.endpoints.values())
                node = self._node = open_node(name, bare_dds=bare_dds) or self._ros.create_node(
                    name, enable_rosout=False, start_parameter_services=False, use_global_arguments=False,
                )
            self._transport = RosEndpoints(node)
            self._executor = self._transport.executor
            if self._transport.native and self.output and not self.damping_only and self.io.get("services"):
                node.enable_services()
            self._subscribe(get_message)
            if self.output:
                if "outputs" in self.io:
                    from .mapped_outputs import output_endpoints

                    self._commands = {key: self._command_type(spec, get_message)
                                      for key, spec in output_endpoints(self.io).items()}
                else:
                    self._command, self._build_command = self._command_type(self.io["joint_command"], get_message)
                if not self.damping_only:
                    self._encode_command = CommandEncoder(self.manifest)
                    modes = self.manifest.controller_modes
                    if self.manifest.live_mode == "calibration" or len(modes) == 1:
                        mode = POSITION_PD if self.manifest.live_mode == "calibration" else modes[0]
                        self._encode_command.prepare(self.device_id, mode)
            elif self._transport.native:
                from .stream import FeedbackStream
                self._stream = FeedbackStream(self)
            # Native feedback is pumped by the spinner even for a single
            # depth-one input. Direct polling is only for synchronous I/O.
            direct = (self.output and (self.damping_only or not self._transport.native)
                      and self._inputs.keys() == {"joint_state"}
                      and self._inputs["joint_state"]["qos"]["depth"] == 1)
            if not direct:
                self._thread = threading.Thread(target=self._spin, daemon=True, name="omo-ros")
                self._thread.start()
            return self
        except BaseException:
            self.__exit__()
            raise

    def __exit__(self, *_exc):
        self._stop_stream()
        self._close_watch()
        self._closing.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join()
        if self._transport:
            self._transport.close()
        if self._node:
            self._node.destroy_node()
        if not self._ros1 and self._ros.ok():
            self._ros.shutdown()

    def _command_type(self, spec, get_message):
        kind = spec["type"]
        if self._transport.native:
            self._node.check_message(kind)
            return kind, None
        command = get_message(kind)
        if self._ros1:
            from ..ros.ros1_fields import build_message

            return command, partial(build_message, command)
        # Python equality merges +0.0 and -0.0. A checksum can distinguish
        # those bit patterns, so materialize every row of an encoded packet.
        encoded = any("encoder" in part for part in spec.get("bindings", {}).values())
        return command, make_command_builder(command, spec.get("fields"), reuse_rows=not encoded)

    def _bind_peer(self, ep, peer, qos):
        # Only the runtime endpoint copy carries this identity, never the project.
        binding = _binding(peer, qos)
        ep["_binding"] = self.dds_peers[ep["name"]] = binding
        return binding["gid"]

    def _subscribe(self, get_message):
        deadline = time.monotonic() + self.timeout
        self._inputs = {}
        self._readers = {}
        self._subscriptions = {}
        for role, ep in self.endpoints.items():
            if ep["direction"] != "read":
                continue
            try:
                peers = _discover_publishers(self._node, ep["name"], deadline)
                qos = _match(ep, peers)
                message_type = ep["type"] if self._transport.native else get_message(ep["type"])
                gid = None
                if ep.get("source") and (self.output or self._transport.native):
                    gid = self._bind_peer(ep, peers[0], qos)
                if self._transport.native:
                    index = self._transport.subscribe(message_type, ep["name"], None, ros_qos(qos, ros1=self._ros1))
                    self._subscriptions[role] = index
                    if self._ros1:
                        self._node.bind_input(index, ep, ep["node"])
                    elif gid is not None:
                        self._node.bind_dds_reader(index, gid)
            except (ImportError, AttributeError, ValueError, TypeError, RuntimeError) as exc:
                if role != "imu" or self.output:
                    raise
                self.warnings.append(f"imu: {exc}")
                continue
            if ep["qos"] is None and not self.output:
                mode = "ROS 1 queue depth 1" if self._ros1 else "discovered QoS"
                self.warnings.append(f"io.qos.{role}: using {mode} for monitoring")
            self._inputs[role] = {**ep, "qos": qos}
            if not self._transport.native:
                self._readers[role] = (make_state_reader(message_type, self.io[role]["fields"], self._convert)
                                       if role == "joint_state" else self._convert)
                self._transport.subscribe(message_type, ep["name"], self._callback(role),
                                          ros_qos(qos, ros1=self._ros1))

    def _entries(self, joints_only=False):
        if not self._transport.native:
            return self._latest
        if self._stream is not None:
            try:
                sample = self._node.api.stream_sample(self._node.handle)
            except RuntimeError as exc:
                raise AdapterError(str(exc)) from exc
            if sample is None:
                return {}  # read-only startup, before the first complete sample
            joint, imu = sample
            return {"joint_state": joint} if imu is None or joints_only else {"joint_state": joint, "imu": imu}
        return {role: entry for role, index in self._subscriptions.items()
                if (not joints_only or role != "imu") and (entry := self._node.latest(index)) is not None}

    def _callback(self, role):
        sequence = 0

        def receive(message):
            nonlocal sequence
            sequence += 1
            if self._ros1:
                rx, stamp = self._node.reception(message, self._inputs[role])
                entry = (rx, stamp, message, sequence)
            else:
                entry = (time.monotonic(), self._now_ns(), message, sequence)
            with self._condition:
                self._latest[role] = entry
                self._condition.notify_all()
        return receive

    def _spin(self):
        try:
            while not self._closing.is_set():
                if self._executor.spin_once(timeout_sec=0.05) and self._transport.native:
                    with self._condition:
                        self._condition.notify_all()
        except Exception as exc:
            with self._condition:
                self._failure = exc
                self._condition.notify_all()

    def _now_ns(self):
        if self._ros1:
            return self._node.now_ns()
        if self._transport.native:
            # Same system clock as the non-simulated, non-remapped live ROS node.
            return time.time_ns()
        return self._node.get_clock().now().nanoseconds

    def _stream_snapshot(self, latest):
        received = {k: v[0] if self.manifest.receipt_clock else v[1] * 1e-9 for k, v in latest.items()}
        raw = {"received_s": max(received.values()), "received_by_role_s": received,
               **{k: v[2] for k, v in latest.items()}}
        if self._mapped:
            self._mapped_times = raw["joint_state"].pop("_input_times", ())
        if self._mapped and "measurements" in raw["joint_state"]:
            raw["measurements"] = raw["joint_state"]["measurements"]
        return latest, raw

    def _snapshot(self, after=None, *, joints_only=False):
        # Never wait on sensor arrival or inference in an armed sender tick.
        if self._stream is not None and self.output:
            # The C++ receiver owns the physical channels and their age.
            # Fetch only its last coherent snapshot, once per request.
            if self._failure:
                raise AdapterError(f"ROS receiver failed: {self._failure}")
            if self._watch is not None:
                self._watch.check()
            return self._stream_snapshot(self._entries(joints_only))
        mapping = self._joint_map if joints_only else self._mapped
        if self._stream is not None:
            mapping = None  # the receiver already combined the physical inputs
        required = self._inputs if self.output and not joints_only else (
            mapping.sources if mapping else ("joint_state",))

        entries = None

        def ready():
            nonlocal entries
            entries = self._entries(joints_only)
            return all(k in entries and entries[k][0] > after for k in required)

        if self._thread is None:
            if after is None and self._transport.native:
                # rcl_wait finishes a complete poll in one call.
                self._executor.spin_once(timeout_sec=0.)
            elif after is None:
                previous = self._entries().get("joint_state")
                self._transport.poll_latest(lambda: self._entries().get("joint_state") is not previous)
            else:
                # Only inspection, before arming, waits for a fresh sample.
                deadline = time.monotonic() + self.timeout
                while not ready():
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    self._executor.spin_once(timeout_sec=remaining)
        with self._condition:
            if after is not None and self._thread is not None:
                self._condition.wait_for(lambda: self._failure or ready(), timeout=self.timeout)
            if self._failure:
                raise AdapterError(f"ROS receiver failed: {self._failure}")
            latest = (entries if entries is not None else self._entries(joints_only)).copy()
        for key in required:
            if key not in latest or (after is not None and latest[key][0] <= after):
                if self._stream is not None and self._mapped:
                    # Only diagnose missing subscriptions on startup failure.
                    # Normal sampling reads one native snapshot for all topics.
                    missing = [self._inputs[role]["name"] for role in self._mapped.sources
                               if self._node.latest(self._subscriptions[role]) is None]
                    if not missing:
                        raise AdapterError("ROS measurement timeout: no aligned sample")
                    raise AdapterError("ROS measurement timeout: " + ", ".join(missing))
                detail = f": {key} ({self._inputs[key]['name']})" if mapping else ""
                raise AdapterError("ROS measurement timeout" + detail)
        if self._watch is not None:
            self._watch.check()
        elif self._ros1:
            # Read-only monitoring can tolerate losing the optional IMU.
            self._node.refresh_graph()
        for role, ep in self._inputs.items():
            if joints_only and role not in required:
                latest.pop(role, None)
                continue
            if self._watch is not None:
                continue  # ROS 1 background monitor.
            try:
                if self._ros1:
                    self._node.check_input(ep["name"], ep["node"])
                else:
                    _match(ep, self._node.get_publishers_info_by_topic(ep["name"]))
            except AdapterError:
                if self.output or role != "imu":
                    raise
                latest.pop(role, None)
        if self._stream is not None:
            return self._stream_snapshot(latest)
        received = {k: v[0] if self.manifest.receipt_clock else v[1] // 10**9 + (v[1] % 10**9) * 1e-9
                    for k, v in latest.items()}
        if mapping:
            return self._assemble(mapping, latest, received, joints_only=joints_only)
        return latest, {
            "received_s": max(received.values()), "received_by_role_s": received,
            **{k: v[2] if self._transport.native else self._readers[k](v[2]) for k, v in latest.items()},
        }

    def _assemble(self, mapping, latest, received, *, joints_only=False):
        # Preserve the age of a repeated publication. Other joints must not
        # renew the lifetime of this packet simply by continuing to arrive.
        receipt = self.io["clocks"] is None
        messages = {k: v[2] if self._transport.native else self._readers[k](v[2])
                    for k, v in latest.items()}
        for role in mapping.sources:
            latest[role], messages[role] = self._mapped_receipt(role, latest[role], messages[role])
            if self.manifest.receipt_clock:
                received[role] = latest[role][0]
            else:
                sec, ns = divmod(latest[role][1], 10**9)
                received[role] = sec + ns * 1e-9
        aligned = None
        if self.output and not joints_only and self._inspected and self._paired:
            # Explicit device-cycle echoes must agree, even when measurement
            # timestamps from independent topics legitimately differ.
            aligned = self._paired[1].get("source_received_s")
        raw, measurements, markers = mapping.snapshot(
            messages, received, receipt=receipt, previous=self._progress, aligned=aligned,
        )
        self._progress.update(markers)
        # A topic can serve multiple logical inputs. Keep one live timer per
        # subscription, outside _paired, even when its newest sample is skewed.
        self._topic_receipts = tuple((self._inputs[k]["name"], latest[k][0]) for k in mapping.sources)
        self._mapped_times = tuple(
            (self._inputs[k]["name"], latest[k][0],
             latest[k][0] if receipt else min(self._accepted[k][2]), latest[k][3])
            for k in mapping.sources
        )
        if self._transport.native and not self._inspected and self.output:
            self._physical = latest.copy()
        if measurements:
            raw["measurements"] = measurements
        entries = [latest[role] for role in mapping.sources]
        joint = (min(e[0] for e in entries), min(e[1] for e in entries),
                 raw["joint_state"], sum(e[3] for e in entries))
        result = {"joint_state": joint}
        imu_source = mapping.imu_source or "imu"
        if imu_source in latest:
            result["imu"] = latest[imu_source]
        return result, raw

    def _mapped_receipt(self, role, entry, message):
        old = self._accepted.get(role)
        if old and old[2] is None:
            old = self._accepted[role] = old[0], old[1], self._markers(role, old[1])
        if old and entry[3] == old[0][3]:
            return old[:2]
        markers = self._markers(role, message)
        if markers and old and markers == old[2]:
            # Faults and takeover flags on a duplicate must still be honored.
            for spec in self._inputs[role]["bindings"].values():
                for key in _STATUS:
                    path = spec["fields"].get(key)
                    if path and _field(message, path) != _field(old[1], path):
                        raise AdapterError(f"{role}: status changed on a duplicate stamp")
            return old[:2]
        if markers and old and any(a <= b for a, b in zip(markers, old[2], strict=True)):
            raise AdapterError(f"{role}: repeated or out-of-order sensor stamp")
        self._accepted[role] = entry, message, markers
        return entry, message

    def _markers(self, role, message):
        markers = []
        endpoint = self._inputs[role]
        specs = endpoint["bindings"].values()
        if role == self._shared_imu:
            specs = (*specs, endpoint["shared_imu"])
        for spec in specs:
            fields = spec["fields"]
            path = fields.get("publish_stamp" if self.manifest.receipt_clock else "stamp")
            if path:
                markers.append(_timestamp(message, {"stamp": path}))
        if role == self._shared_imu and any(t <= 0 for t in markers):
            raise AdapterError(f"{role}: unset sensor stamp")
        return markers

    def _hardware(self, joint):
        fields = self.io["joint_state"]["fields"]
        status = {}
        for key in _HEALTH:
            if key not in fields:
                continue
            value = _field(joint, fields[key])
            if type(value) is not bool:
                raise AdapterError(f"joint_state.{key}: expected boolean hardware status")
            status[key] = value
        return status.get("device_ok"), status.get("manual_takeover")

    def _input_times(self, latest, raw, now, wall=None):
        # The aggregated joint sample carries its physical source times. For
        # direct subscriptions reuse the actual timestamp selected by the port.
        receipt = self.io["clocks"] is None
        topics = self._mapped_times if self._mapped else ()
        for role, entry in latest.items():
            if self._mapped and (role == "joint_state" or self._shared_imu):
                continue
            rx, _, _, sequence = entry
            stamp = rx if receipt else _timestamp(raw[role], self.io[role]["fields"])
            if stamp <= 0:
                stamp = raw["received_by_role_s"][role]
            topics += ((self._inputs[role]["name"], rx, stamp, sequence),)
        if not topics:
            return None
        if receipt:
            return InputTimes("receipt", now, now, topics)
        return InputTimes("ros", wall if wall is not None else self._now_ns() * 1e-9, now, topics)

    def read(self) -> Reading:
        """Use the same per-field conversion as the measured-origin calibration run."""
        latest, raw = self._snapshot(after=0.0)
        now = time.monotonic()
        if any(not 0 < item[0] <= now for item in latest.values()):
            raise AdapterError("missing or future receipt time")
        doc, corrections = self.manifest.document, self._corrections
        profile = corrections.joint_profile
        warnings = list(self.warnings)
        if profile is None:
            warnings.append("Uncalibrated joints in sensor coordinates")
        elif corrections.joint_coordinates == "partial":
            warnings.append("Partial joint calibration. Only configured directions and zero offsets are applied.")
        if ("imu" in self._inputs or self._shared_imu) and not corrections.complete:
            if corrections.imu is None:
                warnings.append("Uncalibrated IMU in sensor coordinates")
            elif any(k.startswith("calibration.imu.") for k in self.manifest.pending):
                warnings.append("Partial IMU calibration. Only configured rotation and biases are applied.")
        clocks = self.io["clocks"] or {}
        if any(clocks.get(k) != "ros" for k in self.manifest.input_roles):
            warnings.append("Using receipt time, measurement clock unverified")
        current_joint = raw["joint_state"]
        try:
            if self.manifest.receipt_clock:
                latest["joint_state"], raw["joint_state"] = self._receipt(
                    "joint_state", latest["joint_state"], current_joint)
                raw["received_by_role_s"]["joint_state"] = latest["joint_state"][0]
            joints = _joints(raw["joint_state"], self.io["joint_state"], doc["joints"],
                             profile["joints"] if profile else None, raw=profile is None)
            stamp = (raw["received_by_role_s"]["joint_state"] if self.manifest.receipt_clock
                     else _timestamp(raw["joint_state"], self.io["joint_state"]["fields"]))
        except (KeyError, TypeError, ValueError, OverflowError, AttributeError) as error:
            raise AdapterError(f"io.joint_state: invalid mapping: {error}") from error
        if stamp <= 0:
            warnings.append("Missing sensor timestamp; showing ROS reception time")
            stamp = raw["received_by_role_s"]["joint_state"]
        elif clocks.get("joint_state") == "ros" and stamp > self._now_ns() * 1e-9:
            raise AdapterError("future joint_state")
        available = True
        if any(k in self.io["joint_state"]["fields"] for k in _HEALTH):
            try:
                ok, takeover = self._hardware(current_joint)
                if ok is False or takeover is True:
                    available = False
                    warnings.append("device unavailable or manual takeover active")
            except AdapterError as exc:
                available = False
                warnings.append(str(exc))
        imu = None
        if "imu" in raw:
            try:
                if self.manifest.receipt_clock:
                    latest["imu"], raw["imu"] = self._receipt("imu", latest["imu"], raw["imu"])
                elif clocks.get("imu") == "ros":
                    imu_stamp = _timestamp(raw["imu"], self.io["imu"]["fields"])
                    if not 0 < imu_stamp <= self._now_ns() * 1e-9:
                        raise AdapterError("unset or future measurement")
                imu = _imu(raw["imu"], self.io["imu"], corrections.imu, raw=corrections.imu is None)
            except (AdapterError, KeyError, TypeError, ValueError, OverflowError, AttributeError) as exc:
                warnings.append(f"imu: {exc}")
        elif "imu" in self._inputs:
            warnings.append("imu: waiting for sensor measurement")
        inputs = tuple(InputStatus(role, role != "imu" or imu is not None) for role in self.manifest.input_roles)
        state = RobotState(self.device_id, 1, latest["joint_state"][3], stamp, IDLE, joints, inputs, imu,
                           measurements=raw.get("measurements"))
        # A monitor may lack an IMU or its clock. Preserve the independent
        # joint display in that case.
        visible = latest if imu is not None else {"joint_state": latest["joint_state"]}
        self.input_times = self._input_times(visible, raw, now)
        return Reading(state, corrections.complete, tuple(warnings), available, corrections.joint_coordinates)

    def inspect_health(self):
        """Called by Supervisor after takeover, before arming. No command is sent."""
        if not self.output or self._publisher is not None:
            raise AuthorityError("not an unused output port")
        report = describe(self.manifest, joints_only=self.damping_only)
        inspect_graph(self._node, report)
        if report["differences"]:
            raise AdapterError("; ".join(report["differences"]))
        mapped = "outputs" in self.io
        commands = self._commands if mapped else {"joint_command": (self._command, self._build_command)}
        publishers, builders = {}, {}
        for key, (command, build) in commands.items():
            ep = self.endpoints[key]
            peers = self._node.get_subscriptions_info_by_topic(ep["name"])
            qos = _match(ep, peers)
            if ep.get("source"):
                # The receiver may only appear once on_start has run.
                self._bind_peer(ep, peers[0], qos)
            pub = self._transport.publisher(command, ep["name"], ros_qos(qos, ros1=self._ros1))
            publishers[key], builders[key] = pub, pub.prepare if self._transport.native else build
            if self._ros1:
                self._node.bind_writer(pub, ep["node"])
        for key, pub in publishers.items():
            if not self._transport.wait_for_receiver(pub, self.timeout, interval=.01):
                raise AdapterError(f"{key}: no matched receiver")
        self._publisher = _Publishers(publishers, builders) if mapped else publishers["joint_command"]
        self._build_command = self._publisher.prepare if mapped else builders["joint_command"]
        if self._ros1:
            # The graph monitor is independent of feedback and command timing.
            targets = [self.endpoints[k] for k in publishers]
            self._watch = self._node.watch_output(self._inputs, targets, list(publishers.values()))
        if self.damping_only:
            # Discard transient history and wait for a live state after discovery.
            self._snapshot(after=time.monotonic())
            self._snapshot(after=time.monotonic())
            self._check_writer()
            self._inspected = True
            return
        if self.manifest.receipt_clock:
            # One retained DDS message is not evidence of a live sensor.
            self._sample(after=time.monotonic())
        health, recording, _ = self._sample(after=time.monotonic())
        report.update(recording, action="inspect", captured_at=time.monotonic())
        self._inspected = True
        return report, health

    def enable(self, guard: Supervisor):
        if (not self.output or self.damping_only or not self._inspected or self._guard is not None
                or not isinstance(guard, Supervisor) or guard.phase != "armed"
                or guard.target != self.device_id or guard.manifest != self.manifest):
            raise AuthorityError("an inspected port and its armed supervisor are required")
        self._guard = guard
        self._mapping = LiveMapping(guard.manifest, guard.target)

    def start_stream(self, lease, log, *, mode=None, duration_s=None, repeat=True):
        if not self._transport.native:
            return None
        from .stream import CommandStream
        if self._stream is not None or self._guard is None or not self.manifest.live_mode:
            raise AuthorityError("periodic writer requires an armed live session")
        self._check_writer()
        self._stream = CommandStream(self, self._guard, lease, log, mode=mode, duration_s=duration_s, repeat=repeat)
        return self._stream

    def _stop_stream(self):
        if self._stream is not None:
            self._stream.close()

    def _close_watch(self):
        if self._watch is not None:
            self._watch.close()
            self._watch = None

    def _check_writer(self):
        if isinstance(self._publisher, _Publishers):
            for key, pub in self._publisher.publishers.items():
                self._check_endpoint(self.endpoints[key], pub)
        else:
            self._check_endpoint(self.endpoints["joint_command"], self._publisher)

    def _check_endpoint(self, ep, publisher):
        if self._ros1:
            if self._watch is None:
                raise AuthorityError("missing ROS 1 graph monitor")
            self._watch.check()
            if not publisher.get_subscription_count():
                raise AuthorityError("joint_command: configured ROS 1 driver disconnected")
            return
        publishers = self._node.get_publishers_info_by_topic(ep["name"])
        if (len(publishers) != 1 or _node_name(publishers[0]) != self._node.get_fully_qualified_name()
                or publishers[0].topic_type != ep["type"]
                or publisher.get_subscription_count() < 1):
            raise AuthorityError("joint_command: exclusive connection unavailable")
        _match(ep, self._node.get_subscriptions_info_by_topic(ep["name"]))

    def _adopt_feedback(self, feedback):
        # Decode the stamp lazily on the next update, never during close.
        if self._mapped:
            self._accepted = {role: (entry, entry[2], None) for role, entry in feedback.items()
                              if entry is not None}
            return
        self._accepted = {role: (entry, entry[2], None) for role, entry in zip(INPUTS, feedback, strict=False)
                          if entry is not None}

    def _receipt(self, role, entry, message):
        if self._mapped and (role == "joint_state" or self._shared_imu):
            return entry, message  # checked individually before aggregation
        # A publication stamp may prove progress, never measurement time.
        path = self.io[role]["fields"].get("publish_stamp")
        if not path:
            return entry, message
        previous = self._accepted.get(role)
        if previous and entry[3] == previous[0][3]:
            return entry, message
        clock = {"stamp": path}
        source = _timestamp(message, clock)
        prev_source = previous[2] if previous else 0
        if prev_source is None:
            prev_source = _timestamp(previous[1], clock)
            self._accepted[role] = previous[0], previous[1], prev_source
        if source > 0 and source == prev_source and (not self.output or self._inspected or role == "imu"):
            return previous[0], previous[1]
        if source <= prev_source:
            raise AdapterError(f"{role}: unset, repeated or out-of-order sensor stamp")
        self._accepted[role] = entry, message, source
        return entry, message

    def _native_health(self, received):
        fields = self.io["joint_state"]["fields"]
        return Health(stamp=received, other_writers=0, inputs_fresh=True, control_connected=True,
                      device_ok=True if "device_ok" in fields else None,
                      takeover=False if "manual_takeover" in fields else None)

    def stream_health(self):
        """Read C++ feedback status without materializing the two ROS messages."""
        return self._native_health(self._node.api.stream_feedback(self._node.handle))

    def _pair(self, latest, raw, now):
        # Only the portable path gets individual, unpaired ROS messages.
        # Status must always reflect the newest packet, even on a duplicate.
        ok, takeover = self._hardware(raw["joint_state"])
        if self.manifest.receipt_clock:
            now = time.monotonic()
            for role in self.manifest.input_roles:
                latest[role], raw[role] = self._receipt(role, latest[role], raw[role])
                raw["received_by_role_s"][role] = latest[role][0]
            raw["received_s"] = max(raw["received_by_role_s"].values())
            if self._mapped:
                raw["received_s"] = max(raw["received_s"], max(raw["source_received_s"].values()))
        receipts = self._topic_receipts
        if self._mapped:
            if "imu" in latest and not self._shared_imu:
                receipts += ((self._inputs["imu"]["name"], latest["imu"][0]),)
        else:
            receipts = tuple((self._inputs[k]["name"], v[0]) for k, v in latest.items())
        # Only a protocol-level meas_stamp shared across packets denotes one
        # hardware cycle. Ordinary joint/IMU timestamps need not coincide.
        if self._mapped and raw["joint_state"].get("meas_stamp", 0) is None:
            if self._paired is None:
                raise AdapterError("inconsistent meas_stamp")
            latest, raw = self._paired
            self._mapped_times = self._paired_times
        stamps = sample_times(self.manifest, raw)
        oldest, newest = min(stamps), max(stamps)
        if self._mapped:
            newest = max(newest, raw["joint_state"]["latest_stamp"])
        issue = None if 0 < oldest <= newest <= now else "unset or future measurement"
        health = Health(stamp=latest["joint_state"][0], other_writers=0, takeover=takeover,
                        device_ok=ok, inputs_fresh=issue is None, control_connected=True, input_issue=issue,
                        topic_receipts=receipts)
        self._oldest = oldest
        return health, latest, raw

    def _sample(self, after=None):
        latest, raw = self._snapshot(after)
        sec, ns = divmod(self._now_ns(), 10**9)
        stamp = {"sec": sec, "nanosec": ns}
        if self._stream is None:
            self._check_writer()
            health, latest, raw = self._pair(latest, raw, sec + ns * 1e-9)
        else:
            health = self._native_health(latest["joint_state"][0])
        if self._mapping is not None:
            self.input_times = self._input_times(latest, raw, time.monotonic(), sec + ns * 1e-9)
        if health.inputs_fresh and ("imu" in latest or self._mapped):
            # This is also the portable fallback immediately after closing
            # a native stream, before stop or damping.
            self._paired = latest, raw
            self._paired_times = self._mapped_times
        if self._mapping is not None:
            raw = LiveSample(raw, latest, self._mapping)
        self._source, self._stamp = raw["joint_state"], stamp
        if self._stream is not None:
            return health, raw, stamp
        recording = {
            "device_id": self.device_id, "adapter": self.manifest.document["adapter"],
            "model": self.manifest.document["robot"]["model"],
            "calibration_version": (self.manifest.calibration or {}).get("version"), "samples": [raw],
        }
        return health, recording, stamp

    def sample(self):
        """Latest sender inputs. The caller also gates control_connected on its live lease."""
        if self._guard is None:
            raise AuthorityError("no armed sender")
        return self._sample()

    def _pending(self, frame, kind):
        guard = self._guard
        if guard is None or frame.kind != kind or guard.pending is not frame:
            raise AuthorityError("no matching supervised write")
        if self._stream is None:
            self._check_writer()
            guard.tick()
            if guard.pending is not frame:
                raise AuthorityError(guard.reason or "supervisor revoked the write")
        return guard

    def send(self, frame, values=_NO_VALUES):
        """Encode the supervised frame once, in the latest device order."""
        guard = self._pending(frame, CONTROL)
        if self._stream is None:
            started = guard.pending_requested_at
            if started is None:
                started = guard.clock()
        encoder = self._encode_command
        if self._stream is not None and isinstance(self._publisher, _Publishers):
            if values is not _NO_VALUES and values != encoder.encode_checked(
                    frame, joint_state=self._source, stamp=self._stamp, sequence=frame.sequence):
                raise AuthorityError("encoded values do not match the pending frame")
            message = self._stream.prepare_outputs(frame)
        elif values is _NO_VALUES and isinstance(self._publisher, Publisher) and isinstance(encoder, CommandEncoder):
            message = encoder.prepare_checked(frame, joint_state=self._source, stamp=self._stamp,
                                              prepare=self._publisher.prepare)
        else:
            encode = encoder.encode_checked if isinstance(encoder, CommandEncoder) else encoder
            expected = encode(frame, joint_state=self._source, stamp=self._stamp, sequence=frame.sequence)
            if values is not _NO_VALUES and expected != values:
                raise AuthorityError("encoded values do not match the pending frame")
            message = self._build_command(expected)
        if self._stream is not None:
            # The periodic writer checks feedback and the frame deadline at
            # the actual first publish, not when Python stages the image.
            self._stream.submit(message, frame)
            return True
        self._before_publish(guard, frame, started)
        self.publish_attempted = True
        if isinstance(self._publisher, _Publishers):
            self._publisher.publish(message, lambda: self._before_publish(guard, frame, started))
        else:
            self._transport.publish(self._publisher, message)
        return True

    def _before_publish(self, guard, frame, started):
        guard.tick()
        if guard.pending is not frame:
            raise AuthorityError(guard.reason or "supervisor revoked the write")
        now = guard.clock()
        if now >= frame.expires_at:
            raise AuthorityError(deadline_error("command expired before publish", started, now, frame.expires_at))
        now = time.monotonic() if self.manifest.receipt_clock else self._now_ns() * 1e-9
        if now < self._oldest:
            raise AuthorityError("future measurement before publish")

    def damping_health(self):
        """Use the same joint generation as the joint-only damping loop."""
        latest, raw = self._snapshot(joints_only=True)
        joint = raw["joint_state"]
        ok, takeover = self._hardware(joint)
        entry = latest["joint_state"]
        if self.manifest.receipt_clock:
            entry, _ = self._receipt("joint_state", entry, joint)
        self._check_writer()
        return Health(stamp=entry[0], other_writers=0, device_ok=ok, takeover=takeover,
                      inputs_fresh=True, control_connected=True, topic_receipts=self._topic_receipts)

    def damp(self, step):
        from .damping import publish_damping
        self._stop_stream()
        return publish_damping(self, step)

    def detach_writer(self):
        """Withdraw only OMO's publisher. This does not attest to physical stop."""
        self._stop_stream()
        self._close_watch()
        writers = (self._publisher.publishers.values() if isinstance(self._publisher, _Publishers)
                   else (self._publisher,))
        if self._publisher is None or not all([self._node.destroy_publisher(p) for p in writers]):
            raise AuthorityError("could not remove OMO writer")
        self._publisher = None

    def stop(self, frame):
        """Terminate ROS output before the supervisor runs project commands."""
        self._stop_stream()
        guard = self._pending(frame, STOP)
        if guard.manifest.lifecycle.damping:
            # Normal damping runs in the live loop. A fault permits only
            # the existing passive fallback, never the subsequent commands.
            guard.abort_output(frame, self.damp, self.detach_writer)
            return False
        guard.finish_commands(frame, self.detach_writer)
        return True
