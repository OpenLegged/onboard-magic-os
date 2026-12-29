"""Read-only robot model downloads from a live observation's verified build."""

from __future__ import annotations

import base64
import hashlib
import os
import tempfile
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import BinaryIO

from botlab._errors import BotLabError
from botlab._mjcf import mjcf_dependencies
from botlab.hil.artifacts import regular_path

from .._errors import OmoError
from ..hil.archive_index import ArchiveIndex

# Independent of the upload chunk advertised in status. The observer receives
# one base64 reply at a time, interleaved with live feedback and heartbeats.
CHUNK = 256 * 1024
MAX_FILES = 1024
MAX_BYTES = 96 * 1024 * 1024
MAX_XML_BYTES = 16 * 1024 * 1024
_DOCUMENTS = {".xml", ".mjcf", ".urdf"}
_ASSETS = {".stl", ".obj", ".msh", ".png", ".jpg", ".jpeg", ".hfield", ".skin"}


def _identity(stat):
    return stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns


@dataclass(frozen=True)
class _Part:
    """An admitted archive range or a separately stored, content-addressed asset."""

    offset: int
    size: int
    blob: Path | None = None
    identity: tuple | None = None

    @contextmanager
    def open(self, source: BinaryIO):
        if self.blob is None:
            source.seek(self.offset)
            yield source
        else:
            # A deployment can have hundreds of meshes. Only open the requested
            # one and reject replacement, including symlinks, between requests.
            with regular_path(self.blob).open("rb") as file:
                if _identity(os.fstat(file.fileno())) != self.identity:
                    raise OmoError("Deployed model asset changed during observation")
                yield file

    def read(self, source: BinaryIO, offset: int, count: int) -> bytes:
        with self.open(source) as file:
            file.seek(self.offset + offset)
            data = file.read(count)
        if len(data) != count:
            raise OmoError("Incomplete robot model file")
        return data

    def digest(self, source: BinaryIO) -> str:
        digest = hashlib.sha256()
        left = self.size
        with self.open(source) as file:
            while left:
                block = file.read(min(left, CHUNK))
                if not block:
                    raise OmoError("Incomplete robot model file")
                digest.update(block)
                left -= len(block)
        return digest.hexdigest()


@dataclass
class Model:
    source: BinaryIO
    entry: str
    files: list[dict]
    parts: list[_Part]

    def manifest(self, chunk: int) -> dict:
        return {"entry": self.entry, "files": self.files, "chunk": chunk}

    def read(self, index: int, offset: int, chunk: int) -> dict:
        if type(index) is not int or not 0 <= index < len(self.parts):
            raise OmoError("Invalid robot model file index")
        part = self.parts[index]
        if type(offset) is not int or not 0 <= offset < part.size:
            raise OmoError("Invalid robot model file offset")
        try:
            data = part.read(self.source, offset, min(chunk, part.size - offset))
        except OSError as exc:
            raise OmoError("Cannot read the deployed robot model") from exc
        return {"index": index, "offset": offset, "data": base64.b64encode(data).decode("ascii")}


def _xml(text: str) -> str:
    if "<!DOCTYPE" in text or "<!ENTITY" in text:
        raise OmoError("Robot model XML must not declare entities")
    return text


def index(source: BinaryIO, asset: dict, *, assets=None) -> Model:
    """Resolve only the observed robot's dependencies, without running any project code.

    The caller owns the verified deployment archive and keeps it open for
    subsequent reads. Stage only XML for the SDK dependency walker. Empty files
    let it resolve binary dependencies without copying meshes or textures.
    """
    from ..manage import _read_archive

    layout = ArchiveIndex()
    _read_archive(source, None, index=layout, assets=assets)
    try:
        with tempfile.TemporaryDirectory() as folder:
            return _index(layout, source, asset, Path(folder).resolve())
    except (BotLabError, ValueError, OSError, RecursionError) as exc:
        raise OmoError("Cannot resolve the deployed robot model") from exc


def _index(layout: ArchiveIndex, source: BinaryIO, asset: dict, root: Path) -> Model:
    entry = asset["path"]
    if Path(entry).suffix.lower() not in _DOCUMENTS:
        raise OmoError("Expected an MJCF or URDF robot model")
    staged: dict[Path, _Part] = {}
    total = xml_bytes = 0

    def stage(relative: Path) -> None:
        nonlocal total, xml_bytes
        name = relative.as_posix()
        if name in layout.files:
            part = _Part(*layout.files[name])
        elif name in layout.assets:
            blob, size = layout.assets[name]
            part = _Part(0, size, blob, _identity(regular_path(blob).stat()))
        else:
            return  # The SDK may try a second, include-relative candidate.
        suffix = relative.suffix.lower()
        if suffix not in _DOCUMENTS | _ASSETS or ":" in name or not name.isprintable():
            raise OmoError("Unsupported robot model dependency")
        total += part.size
        if part.size <= 0 or total > MAX_BYTES or len(staged) >= MAX_FILES:
            raise OmoError("Robot model exceeds the file count or size limit, or contains an empty file")
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        if suffix in _DOCUMENTS:
            xml_bytes += part.size
            if xml_bytes > MAX_XML_BYTES:
                raise OmoError("Robot model XML exceeds the size limit")
            path.write_bytes(part.read(source, 0, part.size))
        else:
            path.touch()
        staged[path] = part

    documents, assets = mjcf_dependencies(root / entry, root=root, materialize=stage, transform=_xml)
    if (documents[root / entry].tag not in {"mujoco", "robot"} or not documents.keys().isdisjoint(assets)
            or any(path.suffix.lower() not in _ASSETS for path in assets)
            or documents.keys() | assets != staged.keys()):
        raise OmoError("Invalid robot model dependencies")
    result = Model(source, entry, [], [])
    for path, part in sorted(staged.items()):
        name = path.relative_to(root).as_posix()
        digest = part.digest(source)
        if name == entry and digest != asset["sha256"]:
            raise OmoError("Robot model differs from the observed project")
        result.files.append({"path": name, "size": part.size, "sha256": digest})
        result.parts.append(part)
    return result
