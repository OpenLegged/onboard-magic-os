"""Adapter manifests.

A manifest is the contract between a model adapter package and the core. It
follows the section list in ``docs/s1-config-and-lifecycle.md`` 2.1: every
field of the schema must be present, and the core never fills a gap with a
default. A value the adapter author has not verified is written ``null``;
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
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from .._errors import ManifestError

ADAPTER_INTERFACE_VERSION = 1
COMMAND_MODES = ("effort", "position_pd")
MANIFEST_FILENAME = "adapter.yaml"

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
    "calibration_schema": "str|map",
}

_WRITER = {"id": "str", "active_if": "argv", "stop": "argv", "start": "argv"}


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
class Manifest:
    path: Path | None
    document: dict[str, Any]
    pending: tuple[str, ...]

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
    def ownership(self) -> Ownership | None:
        """The typed ownership section, or None while any of it is pending."""
        if any(item == "ownership" or item.startswith("ownership.") for item in self.pending):
            return None
        raw = self.document["ownership"]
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


def load_manifest(path: Path | str) -> Manifest:
    """Read and validate the manifest of an adapter directory, or of one file."""
    path = Path(path)
    if path.is_dir():
        path = path / MANIFEST_FILENAME
    return validate_manifest(read_yaml(path), path=path)


def read_yaml(path: Path) -> Any:
    """Use the same strict loader for manifests and device calibration files."""
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as exc:
        raise ManifestError(f"Cannot read adapter manifest or data file {path}: {exc}") from exc
    try:
        return yaml.load(text, Loader=_UniqueKeyLoader)
    except (yaml.YAMLError, RecursionError) as exc:
        raise ManifestError(f"Invalid YAML in {path}: {exc}") from exc


def validate_manifest(document: Any, *, path: Path | None = None) -> Manifest:
    """Check a loaded manifest against the schema and collect its pending fields."""
    pending: list[str] = []
    _check(document, SCHEMA, "", pending)
    _cross_check(document)
    return Manifest(path=path, document=document, pending=tuple(pending))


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
        _require(type(value) in (int, float) and math.isfinite(value) and value > 0, path,
                 "must be a positive number")
    elif schema == "str[]":
        _require(isinstance(value, list) and all(_text(item) for item in value), path,
                 "must be a list of non-empty strings")
    elif schema == "argv":
        _require(isinstance(value, list) and value and all(_text(item) for item in value), path,
                 "must be a non-empty command")
    elif schema == "map":
        _require(isinstance(value, dict), path, "must be a mapping")
        _require(value, path, "empty mapping; use null while unverified")
        _collect_nulls(value, path, pending)
    elif schema == "strmap":
        _check_strmap(value, path, pending)
    elif schema == "strlistmap":
        _check_strlistmap(value, path)
    elif schema == "str|map":
        if isinstance(value, dict):
            _collect_nulls(value, path, pending)
        else:
            _require(_text(value), path, "must be a non-empty string or a mapping")
    elif schema == "list":
        _require(isinstance(value, list), path, "must be a list")
        for index, item in enumerate(value):
            if isinstance(item, dict):
                _collect_nulls(item, f"{path}[{index}]", pending)
            elif item is None:
                pending.append(f"{path}[{index}]")
    elif schema == "writers":
        _require(isinstance(value, list), path, "must be a list")
        for index, writer in enumerate(value):
            _check(writer, _WRITER, f"{path}[{index}]", pending)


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

    ownership = document["ownership"]
    writers = ownership["vendor_writers"]
    if writers is not None:
        ids = [writer["id"] for writer in writers if writer["id"] is not None]
        _require(len(set(ids)) == len(ids), "ownership.vendor_writers", "must not repeat a writer id")


def _check_names(names: list[str], known: Any, path: str, problem: str) -> None:
    """Every name in ``names`` must be a key of, or an entry in, ``known``."""
    for name in names:
        _require(name in known, path, f"{problem} {name!r}")


def _text(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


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
