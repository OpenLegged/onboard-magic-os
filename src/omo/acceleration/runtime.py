"""Verified board-local model selections. Project contents never select a plugin."""

from __future__ import annotations

import hashlib
import importlib
import importlib.metadata
import json
import os
import platform
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

BACKEND_ENTRY_POINT_GROUP = "botlab.inference.backends"
LEGACY_BACKEND_ENTRY_POINT_GROUP = "botlab.hil.backends"
_KNOWN_PROVIDERS = {"rknn": "RKNNLiteNPU", "bpu": "HB_HBMRuntime"}


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def file_digest(path: Path) -> str:
    hasher = hashlib.sha256()
    with path.open("rb") as src:
        for chunk in iter(lambda: src.read(1024 * 1024), b""):
            hasher.update(chunk)
    return hasher.hexdigest()


def read_manifest(folder: Path) -> tuple[dict, str]:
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
    spec, fingerprint = read_manifest(folder)
    return spec, fingerprint, _checked_path(folder, spec)


@dataclass(frozen=True)
class Selection:
    folder: Path
    spec: dict
    options: dict
    # Only set by the built-in GPU selector, never by an artifact manifest.
    original_onnx: bool = False


def load_selection(folder: Path) -> Selection:
    spec, fingerprint = read_manifest(folder)
    record = json.loads((folder / "verified.json").read_bytes())
    if (not isinstance(record, dict) or record.get("passed") is not True
            or record.get("manifest_sha256") != fingerprint
            or not isinstance(record.get("options"), dict)):
        raise ValueError("Verification missing, stale or failed. Run omo accelerate verify")
    return Selection(folder, spec, record["options"])


def verified(folder: Path) -> bool:
    try:
        load_selection(folder)
    except (OSError, ValueError):
        return False
    return True


def verification_benchmark(folder: Path) -> tuple[str, float | None, float | None]:
    """Return ``(recommended, cpu_median_ms, accel_median_ms)`` from ``verified.json``.

    Older artifacts without benchmark fields default to ``"accelerator"``.
    """
    try:
        record = json.loads((folder / "verified.json").read_bytes())
    except (OSError, ValueError):
        return "accelerator", None, None
    if not isinstance(record, dict):
        return "accelerator", None, None
    rec = record.get("recommended")
    cpu_ms = record.get("cpu_median_ms")
    accel_ms = record.get("accel_median_ms")
    return (
        rec if rec in ("cpu", "accelerator") else "accelerator",
        float(cpu_ms) if isinstance(cpu_ms, (int, float)) else None,
        float(accel_ms) if isinstance(accel_ms, (int, float)) else None,
    )


def selected(*, ort_threads: int | None = None) -> dict[str, Selection]:
    """The operator's explicit artifacts, otherwise verified choices for this board."""
    value = os.environ.get("OMO_ACCELERATORS")
    if value is None:
        from . import auto

        board = auto.target() if auto.enabled() else None
        if board is None:
            return {}
        if board[0] == "gpu":
            from . import gpu

            return gpu.selections(auto.cache_home() / board[1], ort_threads)
        folders = auto.cached(board)
    else:
        folders = [Path(item) for item in value.split(os.pathsep)] if value else []
    result = {}
    for folder in folders:
        if not folder.is_absolute():
            raise ValueError("OMO_ACCELERATORS requires absolute artifact directories")
        try:
            choice = load_selection(folder)
        except (OSError, ValueError) as exc:
            raise ValueError(f"Cannot use accelerator {folder}: {exc}") from exc
        key = choice.spec["onnx_sha256"]
        if key in result:
            raise ValueError(f"Multiple accelerators selected for the same ONNX model: {key}")
        result[key] = choice
    return result


def selection_paths(bindings: Mapping[str, Selection]) -> str:
    """An OMO_ACCELERATORS value for one controller, never persisted in the service."""
    paths = [str(choice.folder) for choice in bindings.values()]
    if any(os.pathsep in path for path in paths):
        raise ValueError(f"Accelerator paths cannot contain {os.pathsep!r}")
    return os.pathsep.join(paths)


def _entry_points(group: str, name: str | None = None) -> list[Any]:
    try:
        matches = (
            importlib.metadata.entry_points(group=group)
            if name is None
            else importlib.metadata.entry_points(group=group, name=name)
        )
        return list(matches)
    except TypeError:  # Python 3.8 and 3.9 lack keyword selection.
        entries = list(importlib.metadata.entry_points().get(group, ()))
        return entries if name is None else [ep for ep in entries if ep.name == name]


_BUILTIN_BACKENDS = {
    "rknn": ("omo.acceleration.rknn", "create_backend"),
    "bpu": ("omo.acceleration.bpu", "create_backend"),
    "cuda": ("omo.acceleration.ort_ep", "create_cuda_backend"),
    "tensorrt": ("omo.acceleration.ort_ep", "create_tensorrt_backend"),
    "openvino": ("omo.acceleration.ort_ep", "create_openvino_backend"),
    "qnn": ("omo.acceleration.ort_ep", "create_qnn_backend"),
    "cann": ("omo.acceleration.ort_ep", "create_cann_backend"),
    "huixi": ("omo.acceleration.huixi", "create_backend"),
}


def _is_omo_entry(ep: Any) -> bool:
    """Whether an entry point is OMO's own built-in registration rather than a third-party plugin."""
    value = getattr(ep, "value", None)
    if isinstance(value, str) and value.strip().startswith("omo.acceleration."):
        return True
    dist = getattr(ep, "dist", None)
    dist_name = getattr(dist, "name", None) if dist is not None else None
    return (
        isinstance(dist_name, str)
        and dist_name.replace("_", "-").lower() == "onboard-magic-os"
    )


def _is_recursive_entry(ep: Any) -> bool:
    value = getattr(ep, "value", None)
    return isinstance(value, str) and value.strip() in (
        "omo.acceleration.runtime:create_backend",
        "omo.acceleration.runtime:create_inference_backend",
    )


def _load_direct_factory(spec: str) -> Any:
    module_name, separator, attr_path = spec.partition(":")
    if not separator or not module_name.strip() or not attr_path.strip():
        raise ValueError(f"Expected module:factory import spec, got {spec!r}")
    try:
        target: Any = importlib.import_module(module_name.strip())
    except Exception as exc:
        raise ValueError(f"Cannot import backend module {module_name!r}: {exc}") from exc
    for part in attr_path.strip().split("."):
        try:
            target = getattr(target, part)
        except AttributeError as exc:
            raise ValueError(f"Backend factory {spec!r} not found: {exc}") from exc
    if not callable(target):
        raise ValueError(f"Backend factory {spec!r} is not callable")
    return target


def _builtin_factory(name: str) -> Any | None:
    target = _BUILTIN_BACKENDS.get(name)
    if target is None:
        return None
    module_name, attr = target
    module = importlib.import_module(module_name)
    return getattr(module, attr)


def _resolve_backend_factory(name: str) -> tuple[Any, str]:
    """Resolve a factory: plugins first, then direct specs, built-ins, and legacy HIL plugins."""
    if not isinstance(name, str) or not name.strip():
        raise ValueError("Backend name must be a non-empty string")
    spec = name.strip()
    inference_matches = _entry_points(BACKEND_ENTRY_POINT_GROUP, spec)
    if inference_matches:
        # Let a third-party registration override OMO's built-in entry point of the same name.
        external = [ep for ep in inference_matches if not _is_omo_entry(ep)]
        usable_own = [
            ep for ep in inference_matches
            if not _is_recursive_entry(ep)
        ]
        candidates = external or usable_own
        if len(candidates) > 1:
            raise ValueError(
                f"Expected one installed {BACKEND_ENTRY_POINT_GROUP} plugin for {spec!r}"
            )
        if len(candidates) == 1:
            factory = candidates[0].load()
            if factory is not create_backend:
                return factory, "inference"
            # OMO's own entry point must never recurse through create_backend(); use the built-in below.
    if ":" in spec:
        return _load_direct_factory(spec), "direct"
    factory = _builtin_factory(spec)
    if factory is not None:
        return factory, "builtin"
    legacy_matches = _entry_points(LEGACY_BACKEND_ENTRY_POINT_GROUP, spec)
    if len(legacy_matches) != 1:
        raise ValueError(
            f"Expected one installed {BACKEND_ENTRY_POINT_GROUP} or "
            f"{LEGACY_BACKEND_ENTRY_POINT_GROUP} plugin for {spec!r}"
        )
    return legacy_matches[0].load(), "legacy"


def _is_unified_backend(backend: Any, source: str | None = None) -> bool:
    """True for pure ``botlab.inference.InferenceBackend`` backends (``describe`` + ``open``, no ``load``)."""
    return (
        callable(getattr(backend, "describe", None))
        and callable(getattr(backend, "open", None))
        and not callable(getattr(backend, "load", None))
    )


def create_backend(name, options=None):
    if not isinstance(name, str) or not name.strip():
        raise ValueError("Backend name must be a non-empty string")
    opts = dict(options or {})
    factory, source = _resolve_backend_factory(name)
    backend = factory(**opts)
    if _is_unified_backend(backend, source):
        return backend
    for method in ("describe", "load", "bind", "close"):
        if not callable(getattr(backend, method, None)):
            # No per-call infer() path is left: a backend without bind() cannot run a controller.
            raise ValueError(f"Backend {name!r} is missing {method}(): it must bind resident buffers")
    return backend


def _package_version(name: str) -> str | None:
    try:
        version = importlib.metadata.version(name)
    except importlib.metadata.PackageNotFoundError:
        return None
    return version.strip() if isinstance(version, str) and version.strip() else None


def describe_backends(
    *,
    probe_ort: bool = False,
    ort_providers: Sequence[str] | None = None,
) -> list[dict[str, Any]]:
    """Return discovered inference backends matching BotLab Web's ``runtime.backends[]`` schema.

    Does NOT call ``onnxruntime.get_available_providers()`` unless ``probe_ort=True`` so
    gateway startup avoids probing GPU/NPU providers inside the management process.
    """
    from .hardware import detect_accelerators, detect_board_name

    hardware = detect_board_name() or platform.machine()
    backends: list[dict[str, Any]] = []
    seen: set[str] = set()

    # 1. Built-in ONNX Runtime entry.
    providers: list[str] = []
    ort_version = _package_version("onnxruntime") or _package_version("onnxruntime-gpu")
    if ort_version is not None or ort_providers is not None:
        configured = os.environ.get("OMO_ORT_PROVIDER", "auto").strip()
        if ort_providers is not None:
            providers = list(ort_providers)
        elif probe_ort:
            try:
                import onnxruntime as ort

                providers = list(ort.get_available_providers())
            except Exception:
                providers = []
        primary = (
            configured
            if configured and configured != "auto"
            else (providers[0] if providers else "CPUExecutionProvider")
        )
        entry: dict[str, Any] = {
            "backend": "onnxruntime",
            "provider": primary,
            "hardware": hardware,
            "formats": [".onnx"],
            "status": "ready",
        }
        if ort_version:
            entry["runtime_version"] = ort_version
        backends.append(entry)
        seen.add("onnxruntime")

    # 2. Installed unified plugins from botlab.inference.backends.
    from .ort_ep import OrtEpBackend

    detected = detect_accelerators(ort_providers=providers if (probe_ort or ort_providers is not None) else ())
    detected_by_id = {
        accel["id"]: accel
        for accel in detected
        if isinstance(accel, Mapping) and isinstance(accel.get("id"), str)
    }

    grouped: dict[str, list[Any]] = {}
    for ep in _entry_points(BACKEND_ENTRY_POINT_GROUP):
        ep_name = getattr(ep, "name", None)
        if isinstance(ep_name, str) and ep_name:
            grouped.setdefault(ep_name, []).append(ep)
    for ep_name, entries in grouped.items():
        if ep_name in seen:
            continue
        external = [ep for ep in entries if not _is_omo_entry(ep)]
        candidates = external or entries
        if len(candidates) != 1:
            seen.add(ep_name)
            backends.append({"backend": ep_name, "hardware": hardware, "status": "unavailable"})
            continue
        try:
            loaded = candidates[0].load()
            if loaded is create_backend:
                raise ValueError("recursive backend entry point")
            if not external:
                accel = detected_by_id.get(ep_name)
                if not accel or not accel.get("installed"):
                    continue
            seen.add(ep_name)
            instance = loaded() if callable(loaded) else loaded
            describe = getattr(instance, "describe", None)
            if not callable(describe):
                raise ValueError("backend has no describe()")
            raw_meta = (
                instance.describe(probe_ort=probe_ort)
                if isinstance(instance, OrtEpBackend)
                else describe()
            )
            meta = dict(raw_meta)
            meta.setdefault("backend", ep_name)
            meta.setdefault("status", "ready")
            meta.setdefault("hardware", hardware)
            backends.append(meta)
        except Exception:
            seen.add(ep_name)
            backends.append({"backend": ep_name, "hardware": hardware, "status": "unavailable"})

    # 3. Built-in board drivers (rknn / bpu) that are detected & installed.
    for accel in detected:
        acc_id = accel.get("id")
        if acc_id not in ("rknn", "bpu") or not accel.get("installed") or acc_id in seen:
            continue
        seen.add(acc_id)
        try:
            meta = dict(create_backend(acc_id, {}).describe())
            meta.setdefault("backend", acc_id)
            meta.setdefault("hardware", accel.get("label") or hardware)
            if accel.get("version"):
                meta.setdefault("runtime_version", accel["version"])
            meta.setdefault("status", "ready")
            backends.append(meta)
        except Exception:
            backends.append({"backend": acc_id, "hardware": accel.get("label") or hardware, "status": "unavailable"})

    return backends


def describe_model_backends(
    selections: Mapping[str, Selection] | None = None,
) -> dict[str, dict[str, Any]]:
    """Summarize verified per-model bindings for ``runtime.model_backends``."""
    chosen = selected() if selections is None else selections
    result: dict[str, dict[str, Any]] = {}
    for key, sel in chosen.items():
        spec = sel.spec
        backend_name = spec["backend"]
        info: dict[str, Any] = {
            "backend": backend_name,
            "precision": spec["quant"],
        }
        if not sel.original_onnx:
            info["artifact"] = "model" + spec["format"]
        provider = spec.get("provider") or _KNOWN_PROVIDERS.get(backend_name)
        if backend_name == "huixi" and spec["format"] == ".ref":
            provider = "HuixiRhinoRT"
        if provider:
            info["provider"] = provider
        result[key] = info
    return result


@dataclass(frozen=True)
class _Port:
    name: str
    shape: tuple[int, ...]
    type: str = "tensor(float)"


def port_map(kind, ports):
    """Check the static float32 contract before using any cached model metadata."""
    result = {}
    for port in ports:
        name = port["name"]
        shape = tuple(port["shape"])
        if (not isinstance(name, str) or not name or name in result or port["dtype"] != "float32"
                or not shape or any(type(d) is not int or d <= 0 for d in shape)):
            raise ValueError(f"Invalid {kind} port: {port}")
        result[name] = _Port(name, shape)
    return result


def _ports(kind, expected, actual):
    original = port_map(kind, expected)
    if not original or port_map(kind, actual) != original:
        raise ValueError(f"Accelerator {kind} names or shapes differ from the ONNX model")
    return original


def _session_ports(kind: str, expected: list[dict], ports: Sequence[Any]) -> dict[str, _Port]:
    actual = []
    for port in ports:
        dtype = getattr(port, "dtype", None)
        if dtype is None:
            raw_type = getattr(port, "type", "")
            dtype = "float32" if raw_type in ("tensor(float)", "float32") else raw_type
        actual.append({"name": port.name, "dtype": dtype, "shape": list(port.shape)})
    return _ports(kind, expected, actual)


def check_runtime_identity(spec: dict) -> None:
    if spec.get("backend") == "huixi" and "runtime_identity" in spec:
        from .huixi_ref import cache_identity

        if spec["runtime_identity"] != cache_identity():
            raise ValueError("Huixi runtime changed, verify the REF again")


class AcceleratorSession:
    """The small session interface shared by graph nodes and Model.predict: bound buffers only.

    Supports both OMO's resident-buffer driver shape (``describe`` / ``load`` / ``bind`` /
    ``close``) and the unified ``botlab.inference.InferenceBackend`` shape (``describe`` /
    ``open`` -> ``InferenceSession``).
    """

    def __init__(self, spec, path, options, *, onnx_bytes: bytes | None = None):
        check_runtime_identity(spec)
        self._backend = create_backend(spec["backend"], options)
        meta = self._backend.describe()
        if (meta.get("backend") != spec["backend"]
                or spec["format"] not in meta.get("formats", [spec["format"]])):
            raise ValueError(f"Backend does not support {spec['backend']} {spec['format']}")
        self._delegate = None
        self._handle = None
        self.info = {"backend": spec["backend"], "providers": [meta.get("provider", spec["backend"])],
                     "quant": spec["quant"], "format": spec["format"]}
        if callable(getattr(self._backend, "open", None)) and not callable(getattr(self._backend, "load", None)):
            from botlab.inference import ModelSource

            source = ModelSource(
                resource_id=spec.get("onnx_sha256", ""),
                onnx_bytes=onnx_bytes if onnx_bytes is not None else b"",
                onnx_sha256=spec["onnx_sha256"],
                artifact_path=Path(path) if path is not None else None,
            )
            session = self._backend.open(source, options)
            try:
                self._inputs = _session_ports("input", spec["inputs"], session.get_inputs())
                self._outputs = _session_ports("output", spec["outputs"], session.get_outputs())
            except BaseException:
                session.close()
                raise
            session_info = getattr(session, "info", None)
            if isinstance(session_info, Mapping):
                for k, v in session_info.items():
                    if k not in ("backend", "providers"):
                        self.info[k] = v
                if isinstance(session_info.get("provider"), str):
                    self.info["providers"] = [session_info["provider"]]
                if path is None and session_info.get("providers"):
                    self.info["providers"] = list(session_info["providers"])
            self._delegate = session
            return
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
        if self._delegate is not None:
            bound = self._delegate.bind(shapes)
        elif self._handle is not None:
            bound = self._backend.bind(self._handle)
        else:
            raise RuntimeError("Accelerator session is closed")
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
        if self._delegate is not None:
            session, self._delegate = self._delegate, None
            session.close()
        elif self._handle is not None:
            handle, self._handle = self._handle, None
            self._backend.close(handle)


def open_selected(model: bytes, selections: dict[str, Selection]) -> AcceleratorSession | None:
    key = digest(model)
    choice = selections.get(key)
    if choice is None:
        return None
    if choice.original_onnx:
        from .gpu import open_session, project_pins

        return None if project_pins(key) else open_session(model, choice)
    path = _checked_path(choice.folder, choice.spec)
    session = AcceleratorSession(choice.spec, path, choice.options, onnx_bytes=model)
    session.info["onnx_sha256"] = key
    return session
