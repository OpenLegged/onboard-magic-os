"""Fingerprint a separately installed RhinoForge REF plugin without loading any device code."""
from __future__ import annotations

import json
import os
import platform
from functools import lru_cache
from importlib import metadata, util
from pathlib import Path

from .runtime import BACKEND_ENTRY_POINT_GROUP, digest, file_digest

_SYSTEM_LIBS = (Path("/lib/librhinort.so"), Path("/lib/libHxil.so"), Path("/lib/librpu_api.so"))
_DRIVER = Path("/sys/module/rpu_drv/version")
_DEVICE = Path("/dev/rpu")
_PLUGIN = "omo-huixi-r1"


@lru_cache(maxsize=32)
def _content(path: Path, inode: int, size: int, mtime_ns: int, ctime_ns: int) -> str:
    # Recheck file identity on warm starts without hashing the same installed SDK per model.
    return file_digest(path)


def _fingerprint(path: Path) -> str:
    s = path.stat()
    return _content(path, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns)


def cache_identity() -> str:
    """Invalidate old verification results when the ABI, driver or validation policy changes."""
    if not _DEVICE.exists():
        raise ValueError("Huixi R1 /dev/rpu is unavailable")
    try:
        plugin = metadata.distribution(_PLUGIN)
    except metadata.PackageNotFoundError as exc:
        raise ValueError("Install the optional omo-huixi-r1 plugin on the board") from exc
    root = Path(plugin.locate_file("omo_huixi_r1"))
    entries = [e.value for e in plugin.entry_points if e.group == BACKEND_ENTRY_POINT_GROUP and e.name == "huixi"]
    module = util.find_spec("omo_huixi_r1")
    if (entries != ["omo_huixi_r1:create_backend"] or module is None or not module.origin
            or Path(module.origin).resolve() != (root / "__init__.py").resolve()):
        raise ValueError("Huixi R1 plugin entry point is missing or shadowed")
    engine = root / "omo-r1-engine"
    if not engine.is_file() or not os.access(engine, os.X_OK):
        raise ValueError("Missing or non-executable Huixi R1 engine")
    try:
        identity = [
            "huixi-r1/verify-v1", platform.release(), _DRIVER.read_text().strip(), plugin.version,
            *(_fingerprint(p) for p in (*_SYSTEM_LIBS, root / "__init__.py", engine)),
        ]
    except OSError as exc:
        raise ValueError(f"Huixi R1 runtime is incomplete: {exc}") from exc
    return digest(json.dumps(identity).encode())
