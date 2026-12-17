"""ROS 2 transport in the board's per-run process. Never drives the web physics."""

from __future__ import annotations

import math
import os
import re
import threading
import time
from dataclasses import dataclass
from pathlib import Path

from .._errors import AdapterError, AuthorityError
from ..adapter import Manifest
from ..contract import CONTROL, IDLE, POSITION_PD, STOP, InputStatus, Receipt, RobotState
from ..ros.bus import require_ros
from ..ros.endpoints import RosEndpoints
from ..ros.native import Publisher, open_node
from ..ros.runtime import include_system_packages
from .commands import CommandEncoder, _check_paths, _command_mapping, fill_command
from .graph import INPUTS, _describe_peer, _node_name, describe, inspect_graph
from .mapped_inputs import InputMap
from .reader import ros_qos
from .ros_fields import make_command_builder, make_state_reader
from .samples import LiveMapping, LiveSample, _field, _imu, _joints, _timestamp, sample_times
from .sender import measurement_deadline
from .supervisor import Health, Supervisor
from .timing import deadline_error

_HEALTH = ("device_ok", "manual_takeover")
_STATUS = (*_HEALTH, "stopped")
_NO_VALUES = object()


def ros_command(argv):
    """Only source the board's ROS installation. Projects cannot name a script."""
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


def _nonnegative(value, path):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise AdapterError(f"{path}: expected a nonnegative duration")
    return value


class MissingStopInterface(AdapterError):
    """The adapter cannot request and independently confirm a physical stop."""


def require_output(manifest: Manifest, device_id: str, *, calibration=False) -> Manifest:
    """Resolve one operation without modifying the project or inventing hardware feedback."""
    manifest = manifest.for_live(device_id, calibration=calibration)
    doc = manifest.document
    io = doc["io"]
    # The read-only manifest permits omitted output interfaces. Report these
    # together with its unverified entries, even on the first observation.
    absent = []
    stop = (io.get("services") or {}).get("stop")
    if manifest.uses_stop_service and stop is None:
        absent.append("io.services.stop")
    fields = (io.get("joint_state") or {}).get("fields")
    status = _STATUS if manifest.uses_stop_service else _HEALTH
    if manifest.uses_stop_service and (not isinstance(fields, dict) or not fields.get("stopped")):
        absent.append("io.joint_state.fields.stopped")
    pending = dict.fromkeys((*manifest.output_pending, *absent))
    if pending:
        message = "device profile still pending: " + ", ".join(pending)
        if absent:
            raise MissingStopInterface(message)
        raise AdapterError(message)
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
    for key in ("ttl_s", "health_s"):
        _positive(protection["sender_watchdog"], f"protection.sender_watchdog.{key}")
    if "target_timeout_s" in protection["sender_watchdog"]:
        _nonnegative(protection["sender_watchdog"]["target_timeout_s"], "protection.sender_watchdog.target_timeout_s")
    for key in ("max_age_s", "max_skew_s"):
        _nonnegative(io["freshness"].get(key), f"io.freshness.{key}")
    if manifest.uses_stop_service:
        receipt = protection["stop_receipt"]
        _positive(receipt, "protection.stop_receipt.timeout_s")
        if not receipt.get("accepted"):
            raise AdapterError("protection.stop_receipt.accepted: missing response field")
        _check_paths([receipt["accepted"]])
        if not isinstance(stop, dict) or not isinstance(stop.get("request", {}), dict):
            raise AdapterError("io.services.stop: expected a verified stop service and request")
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
    _check_paths(fields[k] for k in status if k in fields)
    try:
        _command_mapping(doc)
    except (KeyError, TypeError) as exc:
        raise AdapterError(f"io.joint_command: invalid fields or units: {exc}") from exc
    if calibration:
        from .sine import calibration_gains
        calibration_gains(manifest)
    return manifest


@dataclass(frozen=True)
class Reading:
    state: RobotState
    calibrated: bool
    warnings: tuple[str, ...]
    available: bool = True


def _discover_publishers(node, topic, deadline):
    """Startup only. DDS can discover a writer before ROS resolves its node."""
    while True:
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


def _match(endpoint, peers):
    if endpoint["direction"] == "write":
        # A recorder or topic echo is not a second controller. Only the
        # configured driver can satisfy the command subscription.
        peers = [peer for peer in peers if _node_name(peer) == endpoint["node"]]
    if len(peers) != 1:
        raise AdapterError(f"{endpoint['name']}: expected exactly one ROS peer, got {len(peers)}")
    peer = _describe_peer(peers[0])
    for key in ("node", "type"):
        if endpoint[key] != peer[key]:
            raise AdapterError(f"{endpoint['name']}: {key} differs from sim2real.yaml "
                               f"(expected {endpoint[key]}, observed {peer[key]})")
    qos = {key: peer[key] for key in ("reliability", "durability")}
    if (qos["reliability"] not in ("reliable", "best_effort")
            or qos["durability"] not in ("volatile", "transient_local")):
        raise AdapterError(f"{endpoint['name']}: unrecognized ROS QoS")
    if endpoint["qos"] and any(endpoint["qos"][k] != v for k, v in qos.items()):
        raise AdapterError(f"{endpoint['name']}: QoS differs from sim2real.yaml")
    return endpoint["qos"] or {**qos, "depth": 1}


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
        if (("joint_state" not in self.endpoints and not self._mapped) or not layout["vendor_map"]
                or not layout["canonical_order"] or layout["state_space"] != "joint"
                or layout["transmission_plugin"] != "identity"):
            raise AdapterError("missing joint_state or joint-space identity mapping")
        self.warnings = []
        self._condition = threading.Condition()
        self._latest = {}
        self._accepted = {}
        self._paired = self._stream = None
        self.last_stream_sequence = 0
        self._mapping = None
        self._closing = threading.Event()
        self._failure = None
        self._node = self._thread = self._transport = None
        self._publisher = self._guard = self._stop_request = None
        self._inspected = False

    def __enter__(self):
        include_system_packages()
        self._ros = require_ros()
        from rclpy.signals import SignalHandlerOptions
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.utilities import get_message

        self._convert = message_to_ordereddict
        self._ros.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        try:
            name = f"omo_live_{os.getpid()}"
            node = self._node = open_node(name) or self._ros.create_node(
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
            if self.output and not self.damping_only and self.manifest.uses_stop_service:
                from rosidl_runtime_py.utilities import get_service

                stop = self.io["services"]["stop"]
                service = get_service(stop["type"])
                self._request = fill_command(service.Request(), stop.get("request", {}))
                self._client = node.create_client(service, stop["service"])
                if not self._client.wait_for_service(timeout_sec=self.timeout):
                    raise AdapterError("io.services.stop: stop service unavailable")
                self._check_service()
            # With one latest-only input, take the next state directly in
            # the send loop. Multiple inputs and service replies need a spinner.
            if not (self.output and not (self._transport.native and self.manifest.live_mode == "policy")
                    and self._inputs.keys() == {"joint_state"}
                    and self._inputs["joint_state"]["qos"]["depth"] == 1
                    and (self.damping_only or not self.manifest.uses_stop_service)):
                self._thread = threading.Thread(target=self._spin, daemon=True, name="omo-ros")
                self._thread.start()
            return self
        except BaseException:
            self.__exit__()
            raise

    def __exit__(self, *_exc):
        self._stop_stream()
        self._closing.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join()
        if self._transport:
            self._transport.close()
        if self._node:
            self._node.destroy_node()
        if self._ros.ok():
            self._ros.shutdown()

    def _command_type(self, spec, get_message):
        kind = spec["type"]
        if self._transport.native:
            self._node.api.check_message(kind)
            return kind, None
        command = get_message(kind)
        return command, make_command_builder(command, spec.get("fields"), reuse_rows=True)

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
                if self._transport.native:
                    self._subscriptions[role] = self._transport.subscribe(message_type, ep["name"], None, ros_qos(qos))
            except (ImportError, AttributeError, ValueError, TypeError, RuntimeError) as exc:
                if role != "imu" or self.output:
                    raise
                self.warnings.append(f"imu: {exc}")
                continue
            if ep["qos"] is None and not self.output:
                self.warnings.append(f"io.qos.{role}: using discovered QoS for monitoring")
            self._inputs[role] = {**ep, "qos": qos}
            if not self._transport.native:
                self._readers[role] = (make_state_reader(message_type, self.io[role]["fields"], self._convert)
                                       if role == "joint_state" else self._convert)
                self._transport.subscribe(message_type, ep["name"], self._callback(role), ros_qos(qos))

    def _entries(self, joints_only=False):
        if not self._transport.native:
            return self._latest
        if self._stream is not None:
            joint, imu = self._node.api.stream_sample(self._node.handle)
            return {"joint_state": joint} if imu is None or joints_only else {"joint_state": joint, "imu": imu}
        return {role: entry for role, index in self._subscriptions.items()
                if (not joints_only or role != "imu") and (entry := self._node.latest(index)) is not None}

    def _callback(self, role):
        sequence = 0

        def receive(message):
            nonlocal sequence
            sequence += 1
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
        if self._transport.native:
            # Same system clock as the non-simulated, non-remapped live ROS node.
            return time.time_ns()
        return self._node.get_clock().now().nanoseconds

    def _snapshot(self, after=None, *, joints_only=False):
        # Never wait on sensor arrival or inference in an armed sender tick.
        if self._stream is not None:
            # The C++ receiver owns the physical channels and their age.
            # Fetch only its last coherent snapshot, once per policy request.
            if self._failure:
                raise AdapterError(f"ROS receiver failed: {self._failure}")
            latest = self._entries(joints_only)
            received = {k: v[0] if self.manifest.receipt_clock else v[1] * 1e-9 for k, v in latest.items()}
            raw = {"received_s": max(received.values()), "received_by_role_s": received,
                   **{k: v[2] for k, v in latest.items()}}
            if self._mapped and "measurements" in raw["joint_state"]:
                raw["measurements"] = raw["joint_state"]["measurements"]
            return latest, raw
        mapping = self._joint_map if joints_only else self._mapped
        required = self._inputs if self.output and not joints_only else (
            mapping.sources if mapping else ("joint_state",))

        def ready():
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
            latest = self._entries(joints_only).copy()
        for key in required:
            if key not in latest or (after is not None and latest[key][0] <= after):
                detail = f": {key} ({self._inputs[key]['name']})" if mapping else ""
                raise AdapterError("ROS measurement timeout" + detail)
        for role, ep in self._inputs.items():
            if joints_only and role not in required:
                latest.pop(role, None)
                continue
            try:
                _match(ep, self._node.get_publishers_info_by_topic(ep["name"]))
            except AdapterError:
                if self.output or role != "imu":
                    raise
                latest.pop(role, None)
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
            if receipt:
                latest[role], messages[role] = self._mapped_receipt(role, latest[role], messages[role])
                received[role] = latest[role][0] if self.manifest.receipt_clock else latest[role][1] * 1e-9
        max_skew = (self.io["freshness"] or {}).get("max_skew_s")
        aligned = None
        if self.output and not joints_only:
            # _pair checks skew across the entire set (including IMU) and
            # can retain an earlier aligned sample without renewing its age.
            max_skew = None
            if self._inspected and self._paired:
                aligned = self._paired[1].get("source_received_s")
        raw, measurements, markers = mapping.snapshot(
            messages, received, receipt=receipt, max_skew=max_skew, previous=self._progress, aligned=aligned,
        )
        self._progress.update(markers)
        if self._transport.native and not self._inspected and self.output:
            self._physical = latest.copy()
        if measurements:
            raw["measurements"] = measurements
        entries = [latest[role] for role in mapping.sources]
        joint = (min(e[0] for e in entries), min(e[1] for e in entries),
                 raw["joint_state"], sum(e[3] for e in entries))
        result = {"joint_state": joint}
        if "imu" in latest:
            result["imu"] = latest["imu"]
        return result, raw

    def _mapped_receipt(self, role, entry, message):
        old = self._accepted.get(role)
        if old and entry[3] == old[0][3]:
            return old[:2]
        markers = self._markers(role, message)
        if old and old[2] is None:
            old = self._accepted[role] = old[0], old[1], self._markers(role, old[1])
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
        for spec in self._inputs[role]["bindings"].values():
            fields = spec["fields"]
            path = fields.get("publish_stamp", fields.get("stamp"))
            if path:
                markers.append(_timestamp(message, {"stamp": path}))
        return markers

    def _hardware(self, joint):
        fields = self.io["joint_state"]["fields"]
        keys = _STATUS if self.output and not self.damping_only and self.manifest.uses_stop_service else _HEALTH
        status = {}
        for key in keys:
            if key not in fields:
                continue
            value = _field(joint, fields[key])
            if type(value) is not bool:
                raise AdapterError(f"joint_state.{key}: expected boolean hardware status")
            status[key] = value
        return status.get("device_ok"), status.get("manual_takeover")

    def read(self) -> Reading:
        """Monitor independent of takeover. Unknown calibration stays in sensor coordinates."""
        latest, raw = self._snapshot(after=0.0)
        now = time.monotonic()
        configured = (self.io["freshness"] or {}).get("max_age_s", self.timeout)
        age = _nonnegative(configured, "io.freshness.max_age_s") or math.inf
        if not 0 <= now - latest["joint_state"][0] <= age:
            raise AdapterError("stale or future joint_state")
        doc, calibration = self.manifest.document, self.manifest.calibration
        calibrated = bool(calibration and calibration["device_id"] == self.device_id)
        warnings = list(self.warnings)
        if not calibrated:
            warnings.append("Uncalibrated measurements in sensor coordinates")
        clocks = self.io["clocks"] or {}
        if not self.io["freshness"] or any(clocks.get(k) != "ros" for k in self.manifest.input_roles):
            warnings.append("Measurement clock or freshness unverified")
        try:
            joints = _joints(raw["joint_state"], self.io["joint_state"], doc["joints"],
                             calibration["joints"] if calibrated else None, raw=not calibrated)
            stamp = _timestamp(raw["joint_state"], self.io["joint_state"]["fields"])
        except (KeyError, TypeError, ValueError, OverflowError, AttributeError) as error:
            raise AdapterError(f"io.joint_state: invalid mapping: {error}") from error
        if stamp <= 0:
            warnings.append("Missing sensor timestamp; showing ROS reception time")
            stamp = raw["received_by_role_s"]["joint_state"]
        elif clocks.get("joint_state") == "ros" and not 0 <= self._now_ns() * 1e-9 - stamp <= age:
            raise AdapterError("stale or future joint_state")
        available = True
        if any(k in self.io["joint_state"]["fields"] for k in _HEALTH):
            try:
                ok, takeover = self._hardware(raw["joint_state"])
                if ok is False or takeover is True:
                    available = False
                    warnings.append("device unavailable or manual takeover active")
            except AdapterError as exc:
                available = False
                warnings.append(str(exc))
        imu = None
        if "imu" in raw:
            try:
                if not 0 <= now - latest["imu"][0] <= age:
                    raise AdapterError("stale or future measurement")
                if clocks.get("imu") == "ros":
                    imu_stamp = _timestamp(raw["imu"], self.io["imu"]["fields"])
                    skew = (self.io["freshness"] or {}).get("max_skew_s")
                    if imu_stamp <= 0 or not 0 <= self._now_ns() * 1e-9 - imu_stamp <= age:
                        raise AdapterError("stale or future measurement")
                    if clocks.get("joint_state") == "ros" and skew is not None:
                        newest = raw["joint_state"]["latest_stamp"] if self._mapped else stamp
                        if max(newest, imu_stamp) - min(stamp, imu_stamp) > skew:
                            raise AdapterError("excessive sensor skew")
                imu = _imu(raw["imu"], self.io["imu"], calibration["imu"] if calibrated else None,
                           raw=not calibrated)
            except (AdapterError, KeyError, TypeError, ValueError, OverflowError, AttributeError) as exc:
                warnings.append(f"imu: {exc}")
        elif "imu" in self._inputs:
            warnings.append("imu: waiting for sensor measurement")
        inputs = tuple(InputStatus(role, role != "imu" or imu is not None) for role in self.manifest.input_roles)
        state = RobotState(self.device_id, 1, latest["joint_state"][3], stamp, IDLE, joints, inputs, imu,
                           measurements=raw.get("measurements"))
        return Reading(state, calibrated, tuple(warnings), available)

    def _check_service(self):
        # A ROS service client addresses a name, not a specific provider.
        spec = self.io["services"]["stop"]
        providers = []
        for name, namespace in self._node.get_node_names_and_namespaces():
            for service, types in self._node.get_service_names_and_types_by_node(name, namespace):
                if service == spec["service"]:
                    providers.extend((f"{namespace.rstrip('/')}/{name}", kind) for kind in types)
        if providers != [(spec["node"], spec["type"])] or not self._client.service_is_ready():
            raise AuthorityError("missing, ambiguous or unexpected stop service")

    def inspect_health(self):
        """Called by Supervisor after takeover, before arming. No command is sent."""
        if not self.output or self._publisher is not None:
            raise AuthorityError("not an unused output port")
        report = describe(self.manifest, joints_only=self.damping_only)
        inspect_graph(self._node, report)
        if report["differences"]:
            raise AdapterError("; ".join(report["differences"]))
        if not self.damping_only and self.manifest.uses_stop_service:
            self._check_service()
        mapped = "outputs" in self.io
        commands = self._commands if mapped else {"joint_command": (self._command, self._build_command)}
        publishers, builders = {}, {}
        for key, (command, build) in commands.items():
            ep = self.endpoints[key]
            _match(ep, self._node.get_subscriptions_info_by_topic(ep["name"]))
            pub = self._transport.publisher(command, ep["name"], ros_qos(ep["qos"]))
            publishers[key], builders[key] = pub, pub.prepare if self._transport.native else build
        for key, pub in publishers.items():
            if not self._transport.wait_for_receiver(pub, self.timeout, interval=.01):
                raise AdapterError(f"{key}: no matched receiver")
        self._publisher = _Publishers(publishers, builders) if mapped else publishers["joint_command"]
        self._build_command = self._publisher.prepare if mapped else builders["joint_command"]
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

    def start_stream(self, lease, log, *, mode=None):
        if not self._transport.native:
            return None
        from .stream import CommandStream
        if self._stream is not None or self._guard is None or self.manifest.live_mode != "policy":
            raise AuthorityError("periodic writer requires an armed policy")
        self._check_writer()
        self._stream = CommandStream(self, self._guard, lease, log, mode=mode)
        return self._stream

    def _stop_stream(self):
        if self._stream is not None:
            self._stream.close()

    def _check_writer(self):
        if isinstance(self._publisher, _Publishers):
            for key, pub in self._publisher.publishers.items():
                self._check_endpoint(self.endpoints[key], pub)
        else:
            self._check_endpoint(self.endpoints["joint_command"], self._publisher)

    def _check_endpoint(self, ep, publisher):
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
        if self._mapped and role == "joint_state":
            return entry, message  # checked individually before aggregation
        # A publication stamp may prove progress, never measurement time.
        previous = self._accepted.get(role)
        if previous and entry[3] == previous[0][3]:
            return entry, message
        fields = self.io[role]["fields"]
        clock = {"stamp": fields.get("publish_stamp", fields["stamp"])}
        source = _timestamp(message, clock)
        prev_source = previous[2] if previous else 0
        if prev_source is None:
            prev_source = _timestamp(previous[1], clock)
            self._accepted[role] = previous[0], previous[1], prev_source
        if source > 0 and source == prev_source and (self._inspected or role == "imu"):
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
        stamps = sample_times(self.manifest, raw)
        freshness = self.io["freshness"]
        oldest, newest = min(stamps), max(stamps)
        if self._mapped:
            newest = max(newest, raw["joint_state"]["latest_stamp"])
        age, skew = freshness["max_age_s"], freshness["max_skew_s"]
        unaligned = newest > oldest + skew or (self._mapped and raw["joint_state"].get("meas_stamp", 0) is None)
        if self._paired and (not self._mapped or self._inspected) and 0 < oldest <= newest <= now and unaligned:
            # An asynchronous update can temporarily leave one topic ahead.
            # The previous pair keeps its original age and health deadline.
            latest, raw = self._paired
            stamps = sample_times(self.manifest, raw)
            oldest, newest = min(stamps), max(stamps)
            if self._mapped:
                newest = max(newest, raw["joint_state"]["latest_stamp"])
        issue = None
        if not 0 < oldest <= newest <= now:
            issue = "unset or future measurement"
        elif age and now > oldest + age:
            issue = deadline_error("stale input", oldest, now, oldest + age)
        elif newest > oldest + skew:
            issue = deadline_error("sensor skew", oldest, newest, oldest + skew)
        elif not self.manifest.receipt_clock:
            # A frozen ROS clock must not bypass an enabled receive-age limit.
            local = time.monotonic()
            received = min(v[0] for v in latest.values())
            if any(v[0] > local for v in latest.values()):
                issue = "future receipt time"
            elif age and local > received + age:
                issue = deadline_error("stale input at receiver", received, local, received + age)
        # Sender health always tracks the actual joint arrival, even without an age limit.
        health = Health(stamp=latest["joint_state"][0], other_writers=0, takeover=takeover,
                        device_ok=ok, inputs_fresh=issue is None, control_connected=True, input_issue=issue)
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
        if health.inputs_fresh and ("imu" in latest or self._mapped):
            # This is also the portable fallback immediately after closing
            # a native stream, before stop or damping.
            self._paired = latest, raw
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
        deadline = measurement_deadline(self.manifest, self._oldest)
        if now < self._oldest:
            raise AuthorityError("future measurement before publish")
        if not now <= deadline:
            raise AuthorityError(deadline_error("measurement expired before publish", self._oldest, now, deadline))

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
                      inputs_fresh=True, control_connected=True)

    def damp(self, step):
        from .damping import publish_damping
        self._stop_stream()
        return publish_damping(self, step)

    def detach_writer(self):
        """Withdraw only OMO's publisher. This does not attest to physical stop."""
        self._stop_stream()
        writers = (self._publisher.publishers.values() if isinstance(self._publisher, _Publishers)
                   else (self._publisher,))
        if self._publisher is None or not all([self._node.destroy_publisher(p) for p in writers]):
            raise AuthorityError("could not remove OMO writer")
        self._publisher = None

    def stop(self, frame):
        """A successful send only means the stop request was dispatched."""
        self._stop_stream()
        if self._guard is None:
            raise AuthorityError("no armed sender")
        if not self.manifest.uses_stop_service:
            self._guard.abort_output(frame, self.damp, self.detach_writer)
            return False
        self._check_service()
        # The latest status can change during service discovery or a policy
        # failure. In particular, an operator may already have taken over.
        health, _, _ = self._sample()
        self._guard.tick(health)
        self._pending(frame, STOP)
        if self._stop_request is not None:
            raise AuthorityError("stop already requested")
        self._stop_request = frame, self._client.call_async(self._request)
        return True

    def confirm_stop(self):
        """Require service acceptance AND a newer physical stop measurement."""
        guard = self._guard
        if not self._stop_request or not guard.stop_sent or guard.phase != "stopping":
            raise AuthorityError("no supervised stop awaiting confirmation")
        frame, future = self._stop_request
        fields = self.io["joint_state"]["fields"]
        accepted = self.manifest.document["protection"]["stop_receipt"]["accepted"]
        acknowledged_at = None
        while guard.phase == "stopping":
            health, recording, _ = self._sample()
            guard.tick(health)
            if guard.phase != "stopping":
                break
            if acknowledged_at is None and future.done():
                if _field(self._convert(future.result()), accepted) is not True:
                    raise AuthorityError("stop refused by the device")
                acknowledged_at = self._now_ns() * 1e-9, time.monotonic()
            joint = recording["samples"][0]["joint_state"]
            if (acknowledged_at is not None and health.inputs_fresh
                    and (self.manifest.receipt_clock or _timestamp(joint, fields) > acknowledged_at[0])
                    and health.stamp > acknowledged_at[1]
                    and _field(joint, fields["stopped"]) is True):
                receipt = Receipt(True, frame.sequence, None, guard.clock(), frame.target_id,
                                  frame.generation, frame.session, STOP)
                # The old writer must disappear before the supervisor restores the vendor.
                self.detach_writer()
                return receipt, True
            time.sleep(min(0.005, guard.confirmation_s / 10))
        raise AuthorityError(guard.reason or "physical stop unconfirmed")
