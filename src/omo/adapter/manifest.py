"""BotLab project Sim2Real manifests.

A manifest is the contract between a project's robot adapter and the core. It
follows the section list in ``docs/sim2real.md`` 2.1. All
required fields must be present. Omitting the optional joint_command
effort_mode preserves the original feedforward convention. An unverified
required value is written ``null``. Pending fields are retained for inspection.
Live sessions reject missing inputs to their own operation.

Board sessions share one ordered :class:`Lifecycle`. Read-only discovery and state
mapping in ``omo.real`` validate their own endpoint and mapping requirements.
Passing this structural check is never permission to write to a robot.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
from copy import deepcopy
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import yaml
from botlab.compat import is_relative_to, zip

from .._errors import AdapterError, ManifestError
from ..torque_speed import TorqueSpeed, load_simulation_limits

ADAPTER_INTERFACE_VERSION = 1
COMMAND_FIELDS = ("effort", "position", "velocity", "kp", "kd")
PD_EFFORT_MODES = ("zero", "feedforward")
MANIFEST_PATH = Path("config/sim2real.yaml")
DEFAULT_ORT_THREADS = 1
CALIBRATION_SCHEMA = "omo.calibration.v1"

_ID = re.compile(r"[a-z0-9][a-z0-9_-]{0,63}")
_MISSING = "missing; give a value, or null while it is unverified"

# A dict lists the fields an object must have; a string is the kind of a leaf.
# Optional lifecycle steps have their own strict parser, shared with HIL.
SCHEMA: dict[str, Any] = {
    "adapter": {"id": "str", "version": "str", "interface_version": "int"},
    "robot": {"model": "str", "hardware_revision": "str", "model_asset": "map"},
    "capabilities": {"sensors": "str[]"},
    "joints": {
        "canonical_order": "str[]",
        "vendor_map": "strmap",
        "groups": "strlistmap",
        "state_space": "str",
        "command_space": "str",
        "transmission_plugin": "str",
    },
    "limits": {name: "map" for name in ("position", "velocity", "effort", "gains", "slew")},
    "behaviors": {name: "map" for name in ("standby", "stop", "hold", "stand")},
    "io": {
        name: "map"
        for name in ("joint_state", "imu", "joint_command", "rates", "qos", "clocks", "freshness")
    },
    "protection": {
        name: "map" for name in ("sender_watchdog", "hal_or_hardware_watchdog")
    },
    "selfcheck": "list",
    "calibration": "calibration",
}

_CALIBRATION = {
    "schema": "str",
    "device_id": "str",
    "version": "str",
    "joints": "joint_calibrations",
    "imu": {
        "sensor_to_body_wxyz": "quaternion",
        "gyro_bias_rad_s": "vector3",
        "accel_bias_m_s2": "vector3",
    },
}
_JOINT_CALIBRATION = {"direction": "direction", "zero_rad": "finite"}


@dataclass(frozen=True)
class CommandStep:
    command: tuple[str, ...]


@dataclass(frozen=True)
class DampingStep:
    action: str
    kd: float
    duration_s: float


@dataclass(frozen=True)
class Lifecycle:
    """The approved plan is immutable from the first command through cleanup."""

    command_timeout_s: float
    on_start: tuple[CommandStep, ...]
    on_stop: tuple[CommandStep | DampingStep, ...]
    damping_profile_sha256: str | None = None
    damping_topic: str | None = None
    damping_joints: int = 0

    @property
    def damping(self) -> DampingStep | None:
        return self.on_stop[0] if self.on_stop and isinstance(self.on_stop[0], DampingStep) else None


@dataclass(frozen=True)
class ProjectControl:
    """Shared controller settings, kept separate from the device contract."""

    preset: str
    torque_speed: dict[str, TorqueSpeed] | None
    limit_pd_target_to_joint_range: bool
    explicit_position_limits: bool
    preset_gains: dict[str, dict[str, float]] | None = None


@dataclass(frozen=True)
class DeviceCalibration:
    """Conversions for one matched device, distinct from policy readiness."""

    joint_coordinates: str = "sensor"
    joint_profile: dict | None = None
    imu: dict | None = None
    complete: bool = False


def _resolve_imu(fields):
    if not fields:
        return None
    # A rotation is indivisible. Bias components are specified in sensor axes
    # and can be subtracted independently, even without a known mounting.
    rotation = fields.get("sensor_to_body_wxyz")
    if rotation and None in rotation:
        rotation = None
    biases = ("gyro_bias_rad_s", "accel_bias_m_s2")
    if not rotation and not any(v is not None for k in biases for v in fields.get(k) or ()):
        return None
    result = {"sensor_to_body_wxyz": rotation or [1., 0., 0., 0.]}
    for key in biases:
        result[key] = [v if v is not None else 0. for v in fields.get(key) or (None,) * 3]
    return result


@dataclass(frozen=True)
class Manifest:
    path: Path | None
    document: dict[str, Any]
    pending: tuple[str, ...]
    control: ProjectControl | None = None
    lifecycle: Lifecycle | None = None
    live_mode: str | None = None
    live_device: str | None = None
    live_corrections: DeviceCalibration | None = None

    @property
    def settings(self) -> ProjectSettings:
        """Run settings from this validated profile, including the bound damping plan."""
        return _settings(self.lifecycle, *_inference(self.document))

    def corrections_for(self, device: str) -> DeviceCalibration:
        """Bind each known correction once without changing the declared values."""
        if self.live_corrections is not None and device == self.live_device:
            return self.live_corrections
        declared = self.document.get("calibration")
        if (not device or not declared or declared.get("device_id") != device
                or declared.get("schema") != CALIBRATION_SCHEMA or not declared.get("version")):
            return DeviceCalibration()
        fields = declared.get("joints") or {}
        joints = {}
        known = 0
        for name in self.document["joints"]["canonical_order"] or ():
            row = fields.get(name) or {}
            sign, zero = row.get("direction"), row.get("zero_rad")
            known += (sign is not None) + (zero is not None)
            joints[name] = {"direction": sign if sign is not None else 1,
                            "zero_rad": zero if zero is not None else 0.}
        mode = "sensor"
        profile = None
        if known:
            mode = "calibrated" if known == 2 * len(joints) else "partial"
            profile = {**declared, "joints": joints}
        return DeviceCalibration(mode, profile, _resolve_imu(declared.get("imu")),
                                 self.calibration is not None)

    def for_live(self, device: str, *, calibration=False) -> Manifest:
        """Derive timing once per session, leaving unconfigured hardware facts unknown."""
        mode = "calibration" if calibration else "policy"
        if self.live_mode:
            if self.live_mode != mode or self.live_device != device:
                raise AdapterError("live profile belongs to another device or operation")
            return self
        doc = deepcopy(self.document)
        io = doc["io"]
        # Old projects may describe a stop RPC and receipt. Only the approved
        # lifecycle owns shutdown. Never discover or subscribe to legacy gates.
        if isinstance(io.get("services"), dict):
            io["services"].pop("stop", None)
        joint = io.get("joint_state") or {}
        if isinstance(joint.get("fields"), dict):
            joint["fields"].pop("stopped", None)
        for spec in io.get("inputs", {}).values():
            spec["fields"].pop("stopped", None)
        hz = (io["rates"] or {}).get("control_hz")
        if _finite(hz) and hz > 0:
            period = 1 / hz
            if io["freshness"] is None:
                io["freshness"] = {"max_age_s": 2 * period, "max_skew_s": period}
            watchdog = doc["protection"]["sender_watchdog"]
            if watchdog is None or set(watchdog) == {"target_timeout_s"}:
                doc["protection"]["sender_watchdog"] = {
                    "ttl_s": 2 * period, "health_s": 2 * period, **(watchdog or {}),
                }
        return replace(self, document=doc, live_mode=mode, live_device=device,
                       live_corrections=self.corrections_for(device))

    @property
    def sensor_coordinates(self) -> bool:
        return self.live_mode == "calibration" and self.calibration is None

    @property
    def input_roles(self) -> tuple[str, ...]:
        io = self.document["io"]
        if self.live_mode == "calibration" or ("inputs" in io and io["imu"] is None):
            return ("joint_state",)
        return "joint_state", "imu"

    @property
    def receipt_clock(self) -> bool:
        return self.live_mode is not None and self.document["io"]["clocks"] is None

    def permits_sensor_coordinates(self, target: str) -> bool:
        return bool(target and self.sensor_coordinates and self.live_device == target
                    and (self.document["calibration"] or {}).get("device_id") in (None, target))

    @property
    def preset(self) -> str | None:
        return self.control.preset if self.control else None

    @property
    def id(self) -> str | None:
        return self.document["adapter"]["id"]

    @property
    def version(self) -> str | None:
        return self.document["adapter"]["version"]

    @property
    def ready(self) -> bool:
        """True when the entire profile has no pending fields."""
        return not self.pending

    @property
    def required_protection(self) -> dict:
        protection = self.document["protection"]
        return {key: value for key, value in protection.items()
                if key != "stop_receipt"
                and (key != "hal_or_hardware_watchdog" or value is not None)}

    @property
    def unverified_protection(self) -> tuple[str, ...]:
        return tuple(key for key, value in self.required_protection.items()
                     if not value or value.get("verified", key == "sender_watchdog") is not True)

    @property
    def output_pending(self) -> tuple[str, ...]:
        """The live sender never runs named poses or a project selfcheck script.

        Sine validates the hold behaviour separately before any acquisition.
        Legacy stop service and receipt settings are not part of live output.
        """
        unused = {"behaviors.standby", "behaviors.stand", "behaviors.stop", "behaviors.hold", "selfcheck"}
        unused.update(("limits.slew", "protection.hal_or_hardware_watchdog"))
        if self.live_mode:
            unused.update(("io.clocks", "io.freshness", "protection.sender_watchdog"))
            for role in self.input_roles:
                unused.add(f"io.qos.{role}")
        if self.live_mode == "calibration":
            unused.update(key for key in self.pending if key.split(".")[0] == "calibration"
                          or key.startswith(("io.imu.", "io.qos.imu.")))
            unused.update(("io.imu", "io.qos.imu"))
        return tuple(key for key in self.pending if key not in unused)

    @property
    def command_fields(self) -> tuple[str, ...]:
        """Numeric sources selected across all command bindings."""
        fields = (self.document["io"].get("joint_command") or {}).get("fields") or {}
        return tuple(k for k in COMMAND_FIELDS if k in fields)

    @property
    def joint_output_fields(self):
        return _joint_output_fields(self.document)

    @property
    def controller_modes(self) -> tuple[str, ...]:
        """Input frame types, independent of the ROS layout."""
        fields = self.command_fields
        if not fields:
            return ()
        return ("effort",) if fields == ("effort",) else ("position_pd",)

    @property
    def feedforward_joints(self):
        io = self.document["io"]
        if "outputs" not in io:
            # Standalone conditioning has no ROS layout and uses the full target.
            fields = (io.get("joint_command") or {}).get("fields")
            if self.effort_mode == "zero" or (fields is not None and "effort" not in fields):
                return set()
            return set(self.document["joints"]["canonical_order"])
        return {key for spec in io["outputs"].values()
                if "effort" in spec["fields"] and spec.get("effort_mode", "feedforward") == "feedforward"
                for key in (spec["joints"] if "joints" in spec else [spec["joint"]])}

    @property
    def effort_mode(self) -> str:
        """How a position target populates the device's effort field."""
        return _effort_mode(self.document)

    @property
    def calibration(self) -> dict[str, Any] | None:
        """Only a joint calibration run may use an incomplete joint profile."""
        if self.live_mode == "calibration" and self.live_corrections is not None:
            return self.live_corrections.joint_profile
        if any(item == "calibration" or item.startswith("calibration.") for item in self.pending):
            return None
        return self.document["calibration"]


def _positive(value: Any, path: str) -> float:
    _require(_finite(value) and value > 0, path, "must be a positive number")
    return float(value)


def _command(step: Any, path: str) -> CommandStep:
    _require(isinstance(step, dict) and step.keys() == {"command"}, path,
             "expected a single command argument list")
    argv = step["command"]
    _require(isinstance(argv, list) and argv and all(_text(arg) and "\0" not in arg for arg in argv),
             f"{path}.command", "must be a non-empty command argument list")
    return CommandStep(tuple(argv))


def _parse_lifecycle(document: dict[str, Any]) -> Lifecycle | None:
    _require("ownership" not in document, "ownership", "no longer supported, use lifecycle.on_start and on_stop")
    behaviors = document.get("behaviors")
    stop = behaviors.get("stop") if isinstance(behaviors, dict) else None
    if isinstance(stop, dict) and stop.get("mode") == "hold_last_target":
        raise _fail("behaviors.stop.mode", "hold_last_target is no longer supported")

    raw = document.get("lifecycle")
    if raw is None:
        return None
    _require(isinstance(raw, dict), "lifecycle", "must be a mapping")
    for key in raw:
        _require(key in ("on_start", "on_stop", "command_timeout_s"), "lifecycle", f"unknown field {key!r}")
    for key in ("on_start", "on_stop"):
        _require(key in raw, f"lifecycle.{key}", "missing, use [] for no steps")
        _require(isinstance(raw[key], list), f"lifecycle.{key}", "must be a list")
    timeout = _positive(raw.get("command_timeout_s", 25), "lifecycle.command_timeout_s")
    start = tuple(_command(step, f"lifecycle.on_start[{i}]") for i, step in enumerate(raw["on_start"]))
    end: list[CommandStep | DampingStep] = []
    for i, step in enumerate(raw["on_stop"]):
        path = f"lifecycle.on_stop[{i}]"
        if isinstance(step, dict) and "action" in step:
            _require(step["action"] == "damping", f"{path}.action", "expected damping")
            _require(i == 0, path, "damping is only allowed as the first on_stop step")
            _require(step.keys() == {"action", "kd", "duration_s"}, path, "expected action, kd and duration_s")
            kd = _positive(step["kd"], f"{path}.kd")
            duration = _positive(step["duration_s"], f"{path}.duration_s")
            _require(duration <= timeout, f"{path}.duration_s", "must not exceed command_timeout_s")
            end.append(DampingStep("damping", kd, duration))
        else:
            end.append(_command(step, path))
    # An explicit empty plan requests no external actions. A missing plan is distinct.
    return Lifecycle(timeout, start, tuple(end))


def _joint_output_fields(document):
    io = document["io"]
    names = document["joints"]["canonical_order"] or ()
    if "outputs" not in io:
        fields = (io.get("joint_command") or {}).get("fields") or {}
        return dict.fromkeys(names, frozenset(COMMAND_FIELDS).intersection(fields))
    result = {name: set() for name in names}
    for spec in io["outputs"].values():
        for name in spec["joints"] if "joints" in spec else [spec["joint"]]:
            result[name].update(set(COMMAND_FIELDS).intersection(spec["fields"]))
    return result


def _bind_damping(plan: Lifecycle, source: dict, profile: dict, control: ProjectControl | None) -> Lifecycle:
    """Bind approval to the physical output, including any inherited joint layout."""
    _require(all(set(COMMAND_FIELDS) <= fields for fields in _joint_output_fields(profile).values()),
             "io", "damping requires position_pd fields for every joint")
    topic = (profile["io"]["joint_command"] or {}).get("topic")
    _require(_text(topic), "io.joint_command.topic", "required for damping")
    names = profile["joints"]["canonical_order"]
    _require(names, "joints.canonical_order", "required for damping")
    data = {"sim2real": source, "resolved": profile}
    if control and control.preset_gains and profile["behaviors"]["hold"] is None:
        data["hold_gains"] = control.preset_gains
    try:
        canonical = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError, RecursionError) as exc:
        raise _fail("lifecycle", f"cannot fingerprint damping profile: {exc}") from exc
    return replace(plan, damping_profile_sha256=hashlib.sha256(canonical.encode()).hexdigest(),
                   damping_topic=topic, damping_joints=len(names))


@dataclass(frozen=True)
class ProjectSettings:
    """Settings shared by HIL and real runs, even without a device profile."""

    lifecycle: Lifecycle | None = None
    ort_threads: int = DEFAULT_ORT_THREADS
    cpu_affinity: str = "auto"


def _inference(document: dict) -> tuple[int, str]:
    inference = document.get("inference", {})
    _require(isinstance(inference, dict), "inference", "must be a mapping")
    for key in inference:
        _require(key in ("ort_threads", "cpu_affinity"), "inference", f"unknown field {key!r}")
    threads = inference.get("ort_threads", DEFAULT_ORT_THREADS)
    _require(type(threads) is int and 1 <= threads <= 64, "inference.ort_threads",
             "must be an integer between 1 and 64")
    affinity = inference.get("cpu_affinity", "auto")
    _require(affinity in ("auto", "big", "little"), "inference.cpu_affinity",
             "must be auto, big or little")
    return threads, affinity


def _settings(plan: Lifecycle | None, threads: int, affinity: str) -> ProjectSettings:
    if plan is not None and not (plan.on_start or plan.on_stop):
        plan = None
    return ProjectSettings(plan, threads, affinity)


def project_settings(path: Path) -> ProjectSettings:
    """Read the optional run settings before any device handoff.

    Command-only HIL needs no device profile. Damping requires the full manifest.
    """
    if not path.exists():
        return ProjectSettings()
    document = read_yaml(path)
    if document is None:
        return ProjectSettings()
    _require(isinstance(document, dict), "sim2real", "must be a mapping")
    threads, affinity = _inference(document)
    plan = _parse_lifecycle(document)
    if plan is not None and plan.damping is not None:
        plan = validate_manifest(document, path=path).lifecycle
    return _settings(plan, threads, affinity)


def project_lifecycle(path: Path) -> Lifecycle | None:
    """Return only steps needing execution and approval, skipping empty plans."""
    return project_settings(path).lifecycle


def load_manifest(path: Path | str) -> Manifest:
    """Load a BotLab project's config/sim2real.yaml by project or file path."""
    path = Path(path)
    if path.is_dir():
        path = path / MANIFEST_PATH
    elif not path.absolute().match(MANIFEST_PATH.as_posix()):
        raise ManifestError(f"Expected a BotLab project directory or its {MANIFEST_PATH} file: {path}")
    return validate_manifest(read_yaml(path), path=path)


def read_yaml(path: Path) -> Any:
    """Use the same strict loader for manifests and recordings."""
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as exc:
        raise ManifestError(f"Cannot read adapter manifest or data file {path}: {exc}") from exc
    try:
        return yaml.load(text, Loader=_UniqueKeyLoader)
    except (yaml.YAMLError, RecursionError) as exc:
        raise ManifestError(f"Invalid YAML in {path}: {exc}") from exc


def _validate_legacy_simulation(document: dict[str, Any]) -> None:
    """Accept old device profiles without exposing them to the simulator."""
    if "simulation" not in document:
        return
    spec = document["simulation"]
    field = "limit_pd_target_to_joint_range"
    _require(isinstance(spec, dict) and spec.keys() == {field}, "simulation",
             f"expected only {field}")
    _require(type(spec[field]) is bool, f"simulation.{field}", "expected true or false")


def _project_mapping(root: Path, name: str) -> dict:
    """Read data only. Adapter inspection must never import project Python."""
    try:
        path = (root / name).resolve(strict=True)
    except (OSError, RuntimeError, ValueError) as exc:
        raise _fail(name, f"cannot resolve project file: {exc}") from exc
    _require(is_relative_to(path, root) and path.is_file(), name, "expected a file within the project")
    data = read_yaml(path)
    _require(isinstance(data, dict), name, "expected a mapping")
    return data


def _inherit_position_limits(limits, names, preset):
    ranges = preset.get("jointPositionLimits")
    if "jointPositionLimits" not in preset:
        return  # Some devices supply their own limits without a model reference range.
    _require(isinstance(ranges, dict) and ranges.keys() == set(names),
             "jointPositionLimits", "must cover exactly jointNames")
    for name, pair in ranges.items():
        _require(isinstance(pair, list) and len(pair) == 2 and all(map(_finite, pair))
                 and pair[0] <= pair[1], f"jointPositionLimits.{name}", "expected [low, high]")
    if "position" not in limits:
        limits["position"] = ranges
    elif limits["position"] is not None:
        # Explicit device restrictions can narrow the model range, never widen it.
        device = limits["position"]
        _require(isinstance(device, dict) and device.keys() == ranges.keys(),
                 "limits.position", "must cover exactly jointNames")
        for name, pair in device.items():
            low, high = ranges[name]
            _require(isinstance(pair, list) and len(pair) == 2 and all(map(_finite, pair))
                     and low <= pair[0] <= pair[1] <= high,
                     f"limits.position.{name}", "expected a range within jointPositionLimits")


def _bind_project(document: dict, path: Path | None) -> tuple[dict, ProjectControl]:
    """Resolve project inputs without installing another controller on the device."""
    doc = deepcopy(document)
    ref = doc["robot"].pop("preset")
    _require(_text(ref) and ref.endswith(".preset.yaml") and not Path(ref).is_absolute()
             and not any(c in ref for c in ("\\", ":", "\x00"))
             and all(part not in ("", ".", "..") for part in ref.split("/")),
             "robot.preset", "expected a project-relative *.preset.yaml path")
    _require(path is not None, "robot.preset", "requires the project manifest path")
    root = Path(path).parent.parent.resolve()
    preset = _project_mapping(root, ref)
    runtime = _project_mapping(root, "config/runtime.yaml")
    _require(preset.get("kind") == "robot", "robot.preset", "expected a robot preset")
    names = preset.get("jointNames")
    _require(isinstance(names, list) and names and all(map(_text, names))
             and len(set(names)) == len(names) and type(preset.get("actionDimension")) is int
             and len(names) == preset["actionDimension"],
             "jointNames", "expected actionDimension distinct joint names in native order")
    hz = runtime.get("control_hz")
    _require(type(hz) is int and hz > 0, "config/runtime.yaml control_hz", "expected a positive integer")
    for key in ("joints", "io", "limits"):
        _require(isinstance(doc.get(key), dict), key, "expected a mapping")
    _require("canonical_order" not in doc["joints"], "joints.canonical_order", "use preset jointNames")
    doc["joints"]["canonical_order"] = names
    rates = doc["io"].get("rates")
    if rates is not None:
        _require(isinstance(rates, dict), "io.rates", "expected a mapping")
        _require("control_hz" not in rates, "io.rates.control_hz", "use config/runtime.yaml")
        rates["control_hz"] = hz
    explicit_position = "position" in doc["limits"]
    _inherit_position_limits(doc["limits"], names, preset)
    _require("simulation" not in doc, "simulation", "use the preset or config/runtime.yaml")
    _require("conditioning" not in doc, "conditioning",
             "with robot.preset, use the shared controller, preset torqueSpeed and "
             "config/runtime.yaml for transition_s and gravity_guard")
    try:
        curves, check_range = load_simulation_limits(root, {"": preset})
    except AdapterError as exc:
        raise ManifestError(str(exc)) from exc
    gains = {}
    for key in ("kp", "kd"):
        values = preset.get(key)
        if _finite(values):
            values = [values] * len(names)
        if isinstance(values, list) and len(values) == len(names) and all(map(_finite, values)):
            gains[key] = dict(zip(names, values, strict=True))
    return doc, ProjectControl(ref, curves, check_range, explicit_position, gains if len(gains) == 2 else None)


def _normalize_defaults(document: dict) -> None:
    document.setdefault("calibration", None)
    document.setdefault("protection", {})
    for section, keys in (("limits", ("slew", "gains")), ("behaviors", ("hold",)),
                          ("io", ("clocks", "freshness", "imu")),
                          ("protection", ("sender_watchdog", "hal_or_hardware_watchdog"))):
        if isinstance(document.get(section), dict):
            for key in keys:
                document[section].setdefault(key, None)
    calibration = document.get("calibration")
    if isinstance(calibration, dict):
        version = calibration.get("version", "auto")
        if type(version) is int and version >= 0:
            calibration["version"] = str(version)
        elif version == "auto":
            # Explicit null marks provisional data. Never promote it to calibrated.
            payload = {k: v for k, v in calibration.items() if k != "version"}
            try:
                canonical = json.dumps(payload, sort_keys=True, separators=(",", ":"))
            except (TypeError, ValueError, RecursionError) as exc:
                raise _fail("calibration", f"cannot fingerprint calibration: {exc}") from exc
            calibration["version"] = hashlib.sha256(canonical.encode()).hexdigest()
        # Keep omitted fields pending. Never fill neutral values into YAML or
        # pass them off as measured calibration in policy preflight.
        joints = calibration.setdefault("joints", None)
        order = document.get("joints")
        names = order.get("canonical_order") if isinstance(order, dict) else None
        if isinstance(joints, dict) and isinstance(names, list) and all(map(_text, names)):
            for name in names:
                if joints.get(name) is None:
                    joints[name] = {}
                if isinstance(joints[name], dict):
                    for key in _JOINT_CALIBRATION:
                        joints[name].setdefault(key, None)
        io = document.get("io")
        uses_imu = not (isinstance(io, dict) and "inputs" in io and io.get("imu") is None)
        if uses_imu or "imu" in calibration:
            _normalize_imu(calibration)


def _normalize_imu(calibration):
    if calibration.get("imu") is None:
        calibration["imu"] = {}
    if isinstance(calibration["imu"], dict):
        for key in _CALIBRATION["imu"]:
            calibration["imu"].setdefault(key, None)


def validate_manifest(document: Any, *, path: Path | None = None) -> Manifest:
    """Check a loaded manifest against the schema and collect its pending fields."""
    _require(isinstance(document, dict), "sim2real", "must be a mapping")
    source = document
    _inference(document)
    lifecycle = _parse_lifecycle(document)
    control = None
    if isinstance(document.get("robot"), dict) and "preset" in document["robot"]:
        document, control = _bind_project(document, path)
    else:
        document = deepcopy(document)
    io = document.get("io")
    if isinstance(io, dict) and ("inputs" in io or "outputs" in io):
        _require(isinstance(document.get("joints"), dict) and isinstance(document.get("capabilities"), dict),
                 "io", "mapped I/O requires joints and capabilities")
        if "inputs" in io:
            from ..real.mapped_inputs import normalize_inputs

            normalize_inputs(document)
        if "outputs" in io:
            from ..real.mapped_outputs import normalize_outputs

            normalize_outputs(document)
        io.setdefault("joint_command", None)
    _normalize_defaults(document)
    pending: list[str] = []
    schema = SCHEMA.copy()
    if isinstance(io, dict) and "inputs" in io and io["imu"] is None:
        schema["calibration"] = "joint_calibration"
    for section in ("conditioning", "simulation"):
        if section in document:
            schema[section] = "map"
    _check_object({key: value for key, value in document.items() if key not in ("lifecycle", "inference")},
                  schema, "", pending)
    fields = (io["joint_command"] or {}).get("fields")
    selected = set(COMMAND_FIELDS).intersection(fields) if isinstance(fields, dict) else set()
    if selected and selected.isdisjoint(("kp", "kd")):
        pending = [key for key in pending if key != "limits.gains"]
    # Keep legacy settings readable without turning them into requirements
    # in either adapter check or the live motion preflight.
    ignored = ("protection.stop_receipt", "io.services.stop", "io.joint_state.fields.stopped")
    pending = [key for key in pending if not any(key == p or key.startswith(p + ".") for p in ignored)]
    if "inputs" in io and io["imu"] is None:
        pending = [k for k in pending if k not in ("io.imu", "io.qos.imu", "io.clocks.imu")
                   and not k.startswith("calibration.imu.")]
    _validate_legacy_simulation(document)
    _cross_check(document)
    if document.get("conditioning") is not None:
        from ..real.conditioning import validate_conditioning

        try:
            validate_conditioning(document, path)
        except AdapterError as exc:
            raise ManifestError(str(exc)) from exc
    if lifecycle is not None and lifecycle.damping is not None:
        lifecycle = _bind_damping(lifecycle, source, document, control)
    return Manifest(path=path, document=document, pending=tuple(pending), control=control, lifecycle=lifecycle)


def _check(value: Any, schema: Any, path: str, pending: list[str]) -> None:
    if isinstance(schema, dict):
        _check_object(value, schema, path, pending)
    elif value is None:
        pending.append(path)
    elif schema == "str":
        _require(_text(value), path, "must be a non-empty string")
    elif schema == "int":
        _require(type(value) is int, path, "must be an integer")
    elif schema == "str[]":
        _require(isinstance(value, list) and all(_text(item) for item in value), path,
                 "must be a list of non-empty strings")
    elif schema == "map":
        _require(isinstance(value, dict), path, "must be a mapping")
        _require(value, path, "empty mapping; use null while unverified")
        _collect_nulls(value, path, pending)
    elif schema == "strmap":
        _check_strmap(value, path, pending)
    elif schema == "strlistmap":
        _check_strlistmap(value, path)
    elif schema in ("calibration", "joint_calibration"):
        fields = _CALIBRATION
        if schema == "joint_calibration" and isinstance(value, dict) and "imu" not in value:
            fields = {k: v for k, v in fields.items() if k != "imu"}
        _check_object(value, fields, path, pending)
        if value["schema"] is not None:
            _require(value["schema"] == CALIBRATION_SCHEMA, f"{path}.schema",
                     f"expected {CALIBRATION_SCHEMA}")
    elif schema == "joint_calibrations":
        _require(isinstance(value, dict) and value, path, "must be a non-empty mapping")
        for name, joint in value.items():
            _require(_text(name), path, "joint names must be non-empty strings")
            _check_object(joint, _JOINT_CALIBRATION, f"{path}.{name}", pending)
    elif schema == "direction":
        _require(type(value) in (int, float) and value in (-1, 1), path, "must be +1 or -1")
    elif schema == "finite":
        _require(_finite(value), path, "must be a finite number")
    elif schema in ("quaternion", "vector3"):
        size = 4 if schema == "quaternion" else 3
        _require(isinstance(value, list) and len(value) == size, path,
                 f"must be a vector of length {size}")
        for index, component in enumerate(value):
            _check(component, "finite", f"{path}[{index}]", pending)
        if schema == "quaternion" and None not in value:
            _require(abs(math.hypot(*value) - 1.0) <= 1e-3, path, "must be a unit quaternion")
    elif schema == "list":
        _require(isinstance(value, list), path, "must be a list")
        _collect_nulls(value, path, pending)


def _check_object(value: Any, schema: dict[str, Any], path: str, pending: list[str]) -> None:
    _require(isinstance(value, dict), path, "must be a mapping")
    if path == "io":
        schema = {**schema, **{k: "map" for k in ("services", "inputs", "outputs") if k in value}}
    if path == "protection" and "stop_receipt" in value:
        schema = {**schema, "stop_receipt": "map"}
    unknown = [key for key in value if key not in schema]
    if unknown:
        raise _fail(path, f"unknown field {unknown[0]!r}")
    for key, sub in schema.items():
        child = f"{path}.{key}" if path else key
        if key not in value:
            raise _fail(child, _MISSING)
        _check(value[key], sub, child, pending)


def _check_strmap(value: Any, path: str, pending: list[str]) -> None:
    _require(isinstance(value, dict), path, "must be a mapping")
    for key, item in value.items():
        _require(isinstance(key, str) and key, path, "keys must be non-empty strings")
        if item is None:
            pending.append(f"{path}.{key}")
        else:
            _require(_text(item), f"{path}.{key}", "must be a non-empty string")


def _check_strlistmap(value: Any, path: str) -> None:
    _require(isinstance(value, dict), path, "must be a mapping")
    for key, names in value.items():
        _require(isinstance(key, str) and key, path, "keys must be non-empty strings")
        _require(
            isinstance(names, list) and all(_text(name) for name in names),
            f"{path}.{key}",
            "must be a list of non-empty strings",
        )


def _collect_nulls(value: Any, path: str, pending: list[str]) -> None:
    """Record every null leaf inside a free-form mapping or list."""
    if isinstance(value, dict):
        for key, item in value.items():
            _collect_nulls(item, f"{path}.{key}", pending)
    elif isinstance(value, list):
        for index, item in enumerate(value):
            _collect_nulls(item, f"{path}[{index}]", pending)
    elif value is None:
        pending.append(path)


def _effort_mode(document: dict[str, Any]) -> str:
    spec = document["io"].get("joint_command") or {}
    mode = spec.get("effort_mode", "feedforward")
    _require(mode in PD_EFFORT_MODES, "io.joint_command.effort_mode",
             "expected one of " + ", ".join(PD_EFFORT_MODES))
    return mode


def _cross_check(document: dict[str, Any]) -> None:
    """Rules that span more than one field; each skips whatever is pending."""
    adapter = document["adapter"]
    if adapter["id"] is not None:
        _require(_ID.fullmatch(adapter["id"]), "adapter.id",
                 "must use lower-case letters, digits, \"-\" or \"_\", and start with a letter or digit")
    version = adapter["interface_version"]
    if version is not None and version != ADAPTER_INTERFACE_VERSION:
        raise _fail("adapter.interface_version",
                    f"{version} is not supported by this runtime ({ADAPTER_INTERFACE_VERSION})")

    _effort_mode(document)
    io = document["io"]
    command = io.get("joint_command") or {}
    if "outputs" not in io and command.get("fields") is not None:
        from ..real.commands import _mapping

        try:
            _mapping(command)
        except AdapterError as exc:
            raise ManifestError(str(exc)) from exc
    rates = document["io"]["rates"] or {}
    for name in ("control_hz", "command_hz"):
        rate = rates.get(name)
        if rate is not None:
            _require(_finite(rate) and rate > 0, f"io.rates.{name}", "expected a positive finite rate")
    if rates.get("command_hz") is not None and rates.get("control_hz") is not None:
        _require(rates["command_hz"] >= rates["control_hz"], "io.rates.command_hz",
                 "must be at least the policy rate")

    joints = document["joints"]
    order = joints["canonical_order"]
    if order is not None:
        _require(order, "joints.canonical_order", "must name at least one joint")
        _require(len(set(order)) == len(order), "joints.canonical_order", "must not repeat a joint")
    vendor_map = joints["vendor_map"]
    if vendor_map is not None:
        names = [name for name in vendor_map.values() if name is not None]
        _require(len(set(names)) == len(names), "joints.vendor_map",
                 "two joints map to the same vendor name")
    if order is not None and vendor_map is not None:
        _check_names(order, vendor_map, "joints.vendor_map", "joint without a vendor name")
        _check_names(vendor_map, order, "joints.vendor_map", "vendor name of an unknown joint")
    groups = joints["groups"]
    if order is not None and groups is not None:
        _check_names(
            [name for names in groups.values() for name in names], order, "joints.groups",
            "unknown joint",
        )

    calibration = document["calibration"]
    if order is not None and calibration is not None and calibration["joints"] is not None:
        _require(set(calibration["joints"]) == set(order), "calibration.joints",
                 "must cover exactly the canonical joints")


def _check_names(names: list[str], known: Any, path: str, problem: str) -> None:
    """Every name in ``names`` must be a key of, or an entry in, ``known``."""
    for name in names:
        _require(name in known, path, f"{problem} {name!r}")


def _text(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _finite(value: Any) -> bool:
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        # A YAML integer can be larger than the range of a double.
        return False


def _require(condition: bool, path: str, problem: str) -> None:
    if not condition:
        raise _fail(path, problem)


def _fail(path: str, problem: str) -> ManifestError:
    return ManifestError(f"{path}: {problem}")


class _UniqueKeyLoader(yaml.SafeLoader):
    """SafeLoader that rejects duplicate and non-string keys, keeping no silent winner."""


def _construct_mapping(loader: _UniqueKeyLoader, node: yaml.MappingNode, deep: bool = False):
    mapping: dict[str, Any] = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, str):
            raise yaml.constructor.ConstructorError(
                None, None, f"keys must be strings, got {key!r}", key_node.start_mark
            )
        if key in mapping:
            raise yaml.constructor.ConstructorError(
                None, None, f"duplicate key {key!r}", key_node.start_mark
            )
        mapping[key] = loader.construct_object(value_node, deep=deep)
    return mapping


_UniqueKeyLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_mapping
)
