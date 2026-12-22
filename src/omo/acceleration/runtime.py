"""Verified board-local model selections. Project contents never select a plugin."""

from __future__ import annotations

import hashlib
import importlib.metadata
import json
import os
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def file_digest(path: Path) -> str:
    hasher = hashlib.sha256()
    with path.open("rb") as src:
        for chunk in iter(lambda: src.read(1024 * 1024), b""):
            hasher.update(chunk)
    return hasher.hexdigest()


def _manifest(folder: Path) -> tuple[dict, str]:
    raw = (folder / "manifest.json").read_bytes()
    spec = json.loads(raw)
    if (not isinstance(spec, dict) or spec.get("version") != 1
            or not all(isinstance(spec.get(k), str) and spec[k] for k in ("backend", "quant", "format"))
            or not all(isinstance(spec.get(k), str) and re.fullmatch(r"[0-9a-f]{64}", spec[k])
                       for k in ("onnx_sha256", "artifact_sha256"))
            or not re.fullmatch(r"\.[a-zA-Z0-9]+", spec["format"])
            or not all(isinstance(spec.get(k), list) and spec[k] for k in ("inputs", "outputs"))):
        raise ValueError(f"Invalid OMO accelerator manifest in {folder}")
    return spec, digest(raw)


def _checked_path(folder, spec):
    path = folder / ("model" + spec["format"])
    if path.is_symlink() or not path.is_file() or file_digest(path) != spec.get("artifact_sha256"):
        raise ValueError(f"Accelerator artifact missing or changed: {path}")
    return path


def load_artifact(folder: Path) -> tuple[dict, str, Path]:
    spec, fingerprint = _manifest(folder)
    return spec, fingerprint, _checked_path(folder, spec)


@dataclass(frozen=True)
class Selection:
    folder: Path
    spec: dict
    options: dict


def _selection(folder: Path) -> Selection:
    spec, fingerprint = _manifest(folder)
    record = json.loads((folder / "verified.json").read_bytes())
    if (not isinstance(record, dict) or record.get("passed") is not True
            or record.get("manifest_sha256") != fingerprint
            or not isinstance(record.get("options"), dict)):
        raise ValueError("Verification missing, stale or failed. Run omo accelerate verify")
    return Selection(folder, spec, record["options"])


def verified(folder: Path) -> bool:
    try:
        _selection(folder)
    except (OSError, ValueError):
        return False
    return True


def selected() -> dict[str, Selection]:
    """The operator's explicit artifacts, otherwise the ones made for this board's NPU or BPU."""
    value = os.environ.get("OMO_ACCELERATORS")
    if value is None:
        from .auto import cached

        folders = cached()
    else:
        folders = [Path(item) for item in value.split(os.pathsep)] if value else []
    result = {}
    for folder in folders:
        if not folder.is_absolute():
            raise ValueError("OMO_ACCELERATORS requires absolute artifact directories")
        try:
            choice = _selection(folder)
        except (OSError, ValueError) as exc:
            raise ValueError(f"Cannot use accelerator {folder}: {exc}") from exc
        key = choice.spec["onnx_sha256"]
        if key in result:
            raise ValueError(f"Multiple accelerators selected for the same ONNX model: {key}")
        result[key] = choice
    return result


def create_backend(name, options):
    if name == "rknn":
        from .rknn import create_backend as factory
    elif name == "bpu":
        from .bpu import create_backend as factory
    else:
        group = "botlab.hil.backends"
        try:
            matches = list(importlib.metadata.entry_points(group=group, name=name))
        except TypeError:  # Python 3.8 and 3.9 lack keyword selection.
            matches = [ep for ep in importlib.metadata.entry_points().get(group, ()) if ep.name == name]
        if len(matches) != 1:
            raise ValueError(f"Expected one installed botlab.hil.backends plugin for {name!r}")
        factory = matches[0].load()
    backend = factory(**options)
    for method in ("describe", "load", "bind", "close"):
        if not callable(getattr(backend, method, None)):
            # No per-call infer() path is left: a backend without bind() cannot run a controller.
            raise ValueError(f"Backend {name!r} is missing {method}(): it must bind resident buffers")
    return backend


@dataclass(frozen=True)
class _Port:
    name: str
    shape: tuple[int, ...]
    type: str = "tensor(float)"


def _ports(kind, expected, actual):
    def mapping(ports):
        result = {}
        for port in ports:
            name = port["name"]
            shape = tuple(port["shape"])
            if (not isinstance(name, str) or not name or name in result or port["dtype"] != "float32"
                    or not shape or any(type(d) is not int or d <= 0 for d in shape)):
                raise ValueError(f"Invalid {kind} port: {port}")
            result[name] = _Port(name, shape)
        return result

    original = mapping(expected)
    if not original or mapping(actual) != original:
        raise ValueError(f"Accelerator {kind} names or shapes differ from the ONNX model")
    return original


class AcceleratorSession:
    """The small session interface shared by graph nodes and Model.predict: bound buffers only.

    ``bind(shapes)`` hands out the backend's resident float32 buffers as ``inputs`` / ``outputs``
    (by ONNX port name, with the ONNX shapes) and a ``run()`` over them. The caller writes the
    inputs, runs, and reads the outputs; the finite checks are the caller's (botlab's model
    nodes), each once, in the compiled loop.
    """

    def __init__(self, spec, path, options):
        self._backend = create_backend(spec["backend"], options)
        meta = self._backend.describe()
        if (meta.get("backend") != spec["backend"]
                or spec["format"] not in meta.get("formats", [spec["format"]])):
            raise ValueError(f"Backend does not support {spec['backend']} {spec['format']}")
        self.info = {"backend": spec["backend"], "providers": [meta.get("provider", spec["backend"])],
                     "quant": spec["quant"], "format": spec["format"]}
        self._handle, ins, outs = self._backend.load(path)
        try:
            self._inputs = _ports("input", spec["inputs"], ins)
            self._outputs = _ports("output", spec["outputs"], outs)
        except BaseException:
            self.close()
            raise

    def get_inputs(self):
        return list(self._inputs.values())

    def get_outputs(self):
        return list(self._outputs.values())

    def bind(self, shapes):
        if self._handle is None:
            raise RuntimeError("Accelerator session is closed")
        bound = self._backend.bind(self._handle)
        for ports, buffers, kind in ((self._inputs, bound.inputs, "input"), (self._outputs, bound.outputs, "output")):
            if not isinstance(buffers, dict) or buffers.keys() != ports.keys():
                raise ValueError(f"Accelerator {kind} names differ from the ONNX model")
            for name, port in ports.items():
                value = buffers[name]
                if type(value) is not np.ndarray or value.dtype != np.float32 or value.shape != port.shape:
                    raise ValueError(
                        f"Accelerator binds {kind} {name!r} as {getattr(value, 'dtype', type(value))} "
                        f"{getattr(value, 'shape', None)}, expected float32 {port.shape}"
                    )
        return bound

    def close(self):
        if self._handle is not None:
            handle, self._handle = self._handle, None
            self._backend.close(handle)


def open_selected(model: bytes, selections: dict[str, Selection]) -> AcceleratorSession | None:
    key = digest(model)
    choice = selections.get(key)
    if choice is None:
        return None
    path = _checked_path(choice.folder, choice.spec)
    session = AcceleratorSession(choice.spec, path, choice.options)
    session.info["onnx_sha256"] = key
    return session
