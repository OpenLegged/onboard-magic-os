"""Adapter manifests: the contract between a model adapter package and the core."""
from __future__ import annotations

from .manifest import (
    ADAPTER_INTERFACE_VERSION,
    COMMAND_MODES,
    MANIFEST_FILENAME,
    Acquire,
    Manifest,
    Ownership,
    Release,
    Writer,
    load_manifest,
    validate_manifest,
)

__all__ = [
    "ADAPTER_INTERFACE_VERSION",
    "COMMAND_MODES",
    "MANIFEST_FILENAME",
    "Acquire",
    "Manifest",
    "Ownership",
    "Release",
    "Writer",
    "load_manifest",
    "validate_manifest",
]
