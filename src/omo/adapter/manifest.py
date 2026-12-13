"""BotLab project Sim2Real manifests.

A manifest is the contract between a project's robot adapter and the core. It
follows the section list in ``docs/s1-config-and-lifecycle.md`` 2.1. All
required fields must be present. Omitting the optional joint_command
effort_mode preserves the original feedforward convention. An unverified
required value is written ``null``;
such a field is *pending*. A manifest with pending fields still loads, so it
can be inspected, but it is not ``ready`` and the core must not start output
with it.

The ownership code uses :class:`Ownership`. Read-only discovery and state
mapping in ``omo.real`` validate their own endpoint and mapping requirements.
Passing this structural check is never permission to write to a robot.
"""
from __future__ import annotations

import math
import re
from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from .._errors import AdapterError, ManifestError
from ..torque_speed import TorqueSpeed, load_simulation_limits

ADAPTER_INTERFACE_VERSION = 1
COMMAND_MODES = ("effort", "position_pd")
PD_EFFORT_MODES = ("zero", "feedforward")
MANIFEST_PATH = Path("config/sim2real.yaml")
CALIBRATION_SCHEMA = "omo.calibration.v1"

_ID = re.compile(r"[a-z0-9][a-z0-9_-]{0,63}")
_MISSING = "missing; give a value, or null while it is unverified"

# A dict lists the fields an object must have; a string is the kind of a leaf.
# "map" takes any mapping, "str[]" a list of strings, "argv" a non-empty
# command, "writers" the writer list.
SCHEMA: dict[str, Any] = {
    "adapter": {"id": "str", "version": "str", "interface_version": "int"},
    "robot": {"model": "str", "hardware_revision": "str", "model_asset": "map"},
    "capabilities": {"command_modes": "str[]", "sensors": "str[]"},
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
    "ownership": {
        "command_timeout_s": "num",
        "poll_interval_s": "num",
        "acquire": {"probe": "argv", "settle_timeout_s": "num"},
        "release": {"timeout_s": "num"},
        "vendor_writers": "writers",
        "resources": "str[]",
    },
    "protection": {
        name: "map" for name in ("sender_watchdog", "hal_or_hardware_watchdog", "stop_receipt")
    },
    "selfcheck": "list",
    "calibration": "calibration",
}

_WRITER = {"id": "str", "active_if": "argv", "stop": "argv", "start": "argv"}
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
class Writer:
    """Another writer of the command entry, with the commands that own it.

    ``active_if`` exits 0 while the writer is running; ``stop`` and ``start``
    hand it to and from the adapter. Each is an argument list, run without a
    shell.
    """

    id: str
    active_if: tuple[str, ...]
    stop: tuple[str, ...]
    start: tuple[str, ...]


@dataclass(frozen=True)
class Acquire:
    probe: tuple[str, ...]
    settle_timeout_s: float


@dataclass(frozen=True)
class Release:
    timeout_s: float


@dataclass(frozen=True)
class Ownership:
    command_timeout_s: float
    poll_interval_s: float
    acquire: Acquire
    release: Release
    writers: tuple[Writer, ...]
    resources: tuple[str, ...]


@dataclass(frozen=True)
class ProjectControl:
    """Shared controller settings, kept separate from the device contract."""

    preset: str
    torque_speed: dict[str, TorqueSpeed] | None
    limit_pd_target_to_joint_range: bool
    explicit_position_limits: bool


@dataclass(frozen=True)
class Manifest:
    path: Path | None
    document: dict[str, Any]
    pending: tuple[str, ...]
    control: ProjectControl | None = None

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
        """True when no field is pending; only a ready manifest may start output."""
        return not self.pending

    @property
    def effort_mode(self) -> str:
        """How a position_pd command populates the device's effort field."""
        return _effort_mode(self.document)

    @property
    def calibration(self) -> dict[str, Any] | None:
        """Device calibration, with model and adapter identity supplied by the manifest."""
        if any(item == "calibration" or item.startswith("calibration.") for item in self.pending):
            return None
        return self.document["calibration"]

    @property
    def ownership(self) -> Ownership | None:
        """The typed ownership section, or None while any of it is pending."""
        if any(item == "ownership" or item.startswith("ownership.") for item in self.pending):
            return None
        return _ownership(self.document["ownership"])


def _ownership(raw: dict[str, Any]) -> Ownership:
    """Freeze the validated commands so release uses the same plan as acquire."""
    return Ownership(
        command_timeout_s=raw["command_timeout_s"],
        poll_interval_s=raw["poll_interval_s"],
        acquire=Acquire(
            probe=tuple(raw["acquire"]["probe"]),
            settle_timeout_s=raw["acquire"]["settle_timeout_s"],
        ),
        release=Release(timeout_s=raw["release"]["timeout_s"]),
        writers=tuple(
            Writer(
                id=writer["id"],
                active_if=tuple(writer["active_if"]),
                stop=tuple(writer["stop"]),
                start=tuple(writer["start"]),
            )
            for writer in raw["vendor_writers"]
        ),
        resources=tuple(raw["resources"]),
    )


def project_ownership(path: Path) -> Ownership | None:
    """Read only the handoff contract. HIL needs no real output or calibration."""
    if not path.exists():
        return None
    document = read_yaml(path)
    if document is None:
        return None
    _require(isinstance(document, dict), "sim2real", "must be a mapping")
    raw = document.get("ownership")
    if raw is None:
        return None
    _require(isinstance(raw, dict), "ownership", "must be a mapping")
    if "vendor_writers" in raw and raw["vendor_writers"] in (None, []):
        return None
    pending: list[str] = []
    _check(raw, SCHEMA["ownership"], "ownership", pending)
    _require(not pending, "ownership", f"incomplete handoff: {', '.join(pending)}")
    return _ownership(raw)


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
    _require(path.is_relative_to(root) and path.is_file(), name, "expected a file within the project")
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
    return doc, ProjectControl(ref, curves, check_range, explicit_position)


def validate_manifest(document: Any, *, path: Path | None = None) -> Manifest:
    """Check a loaded manifest against the schema and collect its pending fields."""
    control = None
    if (isinstance(document, dict) and isinstance(document.get("robot"), dict)
            and "preset" in document["robot"]):
        document, control = _bind_project(document, path)
    pending: list[str] = []
    schema = SCHEMA.copy()
    if isinstance(document, dict):
        for section in ("conditioning", "simulation"):
            if section in document:
                schema[section] = "map"
    _check(document, schema, "", pending)
    _validate_legacy_simulation(document)
    _cross_check(document)
    if document.get("conditioning") is not None:
        from ..real.conditioning import validate_conditioning

        try:
            validate_conditioning(document, path)
        except AdapterError as exc:
            raise ManifestError(str(exc)) from exc
    return Manifest(path=path, document=document, pending=tuple(pending), control=control)


def _check(value: Any, schema: Any, path: str, pending: list[str]) -> None:
    if isinstance(schema, dict):
        _check_object(value, schema, path, pending)
    elif value is None:
        pending.append(path)
    elif schema == "str":
        _require(_text(value), path, "must be a non-empty string")
    elif schema == "int":
        _require(type(value) is int, path, "must be an integer")
    elif schema == "num":
        _require(_finite(value) and value > 0, path, "must be a positive number")
    elif schema == "str[]":
        _require(isinstance(value, list) and all(_text(item) for item in value), path,
                 "must be a list of non-empty strings")
    elif schema == "argv":
        _require(isinstance(value, list) and value and all(_text(item) and "\0" not in item for item in value), path,
                 "must be a non-empty command")
    elif schema == "map":
        _require(isinstance(value, dict), path, "must be a mapping")
        _require(value, path, "empty mapping; use null while unverified")
        _collect_nulls(value, path, pending)
    elif schema == "strmap":
        _check_strmap(value, path, pending)
    elif schema == "strlistmap":
        _check_strlistmap(value, path)
    elif schema == "calibration":
        _check_object(value, _CALIBRATION, path, pending)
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
    elif schema == "writers":
        _require(isinstance(value, list), path, "must be a list")
        for index, writer in enumerate(value):
            _check(writer, _WRITER, f"{path}[{index}]", pending)
        ids = [writer["id"] for writer in value if writer["id"] is not None]
        _require(len(set(ids)) == len(ids), path, "must not repeat a writer id")


def _check_object(value: Any, schema: dict[str, Any], path: str, pending: list[str]) -> None:
    _require(isinstance(value, dict), path, "must be a mapping")
    if path == "io" and "services" in value:
        # Optional for machines whose entire interface consists of topics.
        schema = {**schema, "services": "map"}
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

    modes = document["capabilities"]["command_modes"]
    if modes is not None:
        _require(modes, "capabilities.command_modes", "must name at least one mode")
        _check_names(modes, COMMAND_MODES, "capabilities.command_modes", "unknown command mode")

    _effort_mode(document)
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
