"""A checked layout for one immutable, uncompressed controller archive.

The release store verifies the manifest and the entire blob on every use. Only
file ranges and successful plan checks live here. No second on-disk tree to
trust, no retained model bytes, and nothing writable shared by two runs.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path


@dataclass
class ArchiveIndex:
    files: dict[str, tuple[int, int]] = field(default_factory=dict)
    assets: dict[str, tuple[Path, int]] = field(default_factory=dict)
    targets: set[str] = field(default_factory=set)

    def copy_to(self, archive: Path, folder: Path, *, settings_only=False) -> None:
        """Materialize the admitted regular files without traversing the tar."""
        with archive.open("rb", buffering=0) as source:
            for name, (offset, size) in self.files.items():
                # A prepared worker already owns all policy assets. The new
                # sender and lifecycle runner need only the device profile.
                if (settings_only and name not in ("config/sim2real.yaml", "config/runtime.yaml")
                        and not name.endswith(".preset.yaml")):
                    continue
                path = folder / name
                path.parent.mkdir(parents=True, exist_ok=True)
                with path.open("xb") as out:
                    _copy(source, out, offset, size)
                path.chmod(0o644)
        if settings_only:
            return
        for name, (blob_path, size) in self.assets.items():
            materialize_blob(blob_path, folder / name, size)


def materialize_blob(blob_path: Path, target: Path, size: int) -> None:
    """Copy one content-addressed asset blob into a run workspace using in-kernel range copy when available."""
    target.parent.mkdir(parents=True, exist_ok=True)
    with blob_path.open("rb", buffering=0) as source, target.open("xb") as out:
        _copy(source, out, 0, size)
    target.chmod(0o644)


def _copy(source, out, offset: int, size: int) -> None:
    """Use Linux's in-kernel file copy where possible, including partial copies."""
    source.seek(offset)
    if hasattr(os, "copy_file_range"):
        while size:
            try:
                copied = os.copy_file_range(source.fileno(), out.fileno(), size)
            except OSError:
                # Filesystems and kernels without range-copy support.
                break
            if not copied:
                break
            size -= copied
    while size:
        data = source.read(min(size, 256 * 1024))
        if not data:
            raise OSError("short read from the controller archive")
        out.write(data)
        size -= len(data)
