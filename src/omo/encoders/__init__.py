"""Discover versioned packet encoders shipped in this package.

Each vendor owns one module. Only the installed package is searched, never
a project directory, a Python path from YAML or an external entry point.
"""
from __future__ import annotations

import re
from functools import lru_cache
from importlib import import_module
from pkgutil import iter_modules

_NAME = re.compile(r"([a-z][a-z0-9_]*)\.([a-z][a-z0-9_]*\.v[1-9][0-9]*)")


@lru_cache(maxsize=None)
def _vendor(name):
    for module in iter_modules(__path__):
        if not module.ispkg and module.name == name:
            try:
                protocols = import_module(f"{__name__}.{module.name}").ENCODERS
            except (ImportError, AttributeError) as exc:
                raise ValueError(f"cannot load encoder module {name!r}: {exc}") from exc
            if isinstance(protocols, dict):
                return protocols
            raise ValueError(f"{name}.ENCODERS must be a mapping")
    raise ValueError(f"unknown encoder vendor {name!r}")


def resolve(name):
    """Resolve an installed <vendor>.<packet>.v<version> before opening a writer."""
    match = isinstance(name, str) and _NAME.fullmatch(name)
    if not match:
        raise ValueError("expected encoder vendor.packet.vN")
    vendor, key = match.groups()
    protocols = _vendor(vendor)
    if key not in protocols:
        raise ValueError(f"unknown encoder {name!r}")
    codec = protocols[key]
    if not (getattr(codec, "message_type", None) and isinstance(codec.message_type, str)
            and isinstance(getattr(codec, "unused", {}), dict)
            and isinstance(getattr(codec, "fields", {}), dict)
            and callable(getattr(codec, "validate", None)) and callable(getattr(codec, "encode", None))):
        raise ValueError(f"invalid encoder contract for {name!r}")
    return codec
