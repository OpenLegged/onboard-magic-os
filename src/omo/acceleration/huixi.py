"""Thin Huixi NPU backend adapter for OMO controllers.

The official Huixi vendor runtime is imported lazily only when a model is opened. No vendor
package is required to import OMO or probe hardware. A missing SDK raises an actionable error
instead of silently running the model on the CPU.
"""

from __future__ import annotations

import importlib
import importlib.util
import os
import sys
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

_RUNTIME_ENV = "OMO_HUIXI_RUNTIME"
_DEFAULT_RUNTIME_MODULES = ("huixi", "huixi_sdk")


def _guidance() -> str:
    return (
        "Install the official Huixi SDK (NPU runtime) for this board, set OMO_HUIXI_RUNTIME "
        "to its Python module or runtime file (or pass runtime_module={...} in the backend "
        "options), or install/register a 'huixi' backend plugin under the "
        "'botlab.inference.backends' entry-point group. The Huixi backend never falls back to CPU."
    )


def _import_runtime_module(source: str) -> Any:
    text = source.strip()
    if not text:
        raise RuntimeError(f"Huixi NPU runtime path is empty. {_guidance()}")
    path = Path(text).expanduser()
    looks_like_path = text.endswith(".py") or "/" in text or "\\" in text or path.is_file()
    if looks_like_path:
        if not path.is_file():
            raise RuntimeError(f"Huixi NPU runtime file {path} does not exist. {_guidance()}")
        return _load_module_from_path(path)
    try:
        return importlib.import_module(text)
    except Exception as exc:
        raise RuntimeError(
            f"Cannot import Huixi NPU runtime module {text!r}: {exc}. {_guidance()}"
        ) from exc


def _load_module_from_path(path: Path) -> Any:
    name = f"_omo_huixi_runtime_{abs(hash(str(path.resolve()))):x}"
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot load Huixi NPU runtime file {path}. {_guidance()}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    try:
        spec.loader.exec_module(module)
    except Exception as exc:
        sys.modules.pop(name, None)
        raise RuntimeError(
            f"Cannot execute Huixi NPU runtime file {path}: {exc}. {_guidance()}"
        ) from exc
    return module


def _resolve_runtime(runtime_module: Any, env_value: str | None) -> Any:
    if runtime_module is not None:
        if isinstance(runtime_module, str):
            if not runtime_module.strip():
                raise RuntimeError(f"Huixi NPU runtime_module is empty. {_guidance()}")
            return _import_runtime_module(runtime_module)
        if isinstance(runtime_module, (bytes, bytearray, memoryview)):
            raise RuntimeError(f"Invalid Huixi NPU runtime_module. {_guidance()}")
        return runtime_module
    if env_value is not None and env_value.strip():
        return _import_runtime_module(env_value)
    for name in _DEFAULT_RUNTIME_MODULES:
        try:
            return importlib.import_module(name)
        except ImportError:
            continue
        except Exception as exc:
            raise RuntimeError(
                f"Cannot import Huixi NPU runtime module {name!r}: {exc}. {_guidance()}"
            ) from exc
    raise RuntimeError(
        f"Huixi NPU runtime SDK (official Huixi SDK) is unavailable. {_guidance()}"
    )


def _normalize_dtype(raw: Any, port_name: str) -> str:
    if raw is None:
        return "float32"
    text = str(raw).strip().lower()
    if text.startswith("tensor(") and text.endswith(")"):
        text = text[7:-1].strip()
    aliases = {"float": "float32", "f32": "float32", "float32": "float32", "np.float32": "float32"}
    dtype = aliases.get(text, text)
    if dtype != "float32":
        raise ValueError(f"Huixi port {port_name!r} requires float32, got {raw!r}")
    return "float32"


def _static_shape(raw: Any, port_name: str) -> tuple[int, ...]:
    if raw is None:
        raise ValueError(f"Huixi port {port_name!r} is missing a static shape")
    try:
        dims = tuple(raw)
    except TypeError as exc:
        raise ValueError(f"Huixi port {port_name!r} has an invalid shape {raw!r}") from exc
    if not dims or any(type(dim) is not int or dim <= 0 for dim in dims):
        raise ValueError(
            f"Huixi port {port_name!r} requires static positive dimensions, got {dims!r}"
        )
    return dims


def _make_port(name: Any, shape: Any, dtype: Any) -> Any:
    from botlab.inference import PortMeta

    if not isinstance(name, str) or not name:
        raise ValueError(f"Invalid Huixi port name {name!r}")
    normalized = _normalize_dtype(dtype, name)
    dims = _static_shape(shape, name)
    return PortMeta(name=name, dtype=normalized, shape=dims, is_tensor=True)


def _side_entries(kind: str, raw: Any) -> list[Any]:
    if raw is None:
        raise ValueError(f"Huixi model does not expose {kind} ports")
    if isinstance(raw, Mapping):
        if "name" in raw and "shape" in raw:
            return [raw]
        entries = []
        for name, value in raw.items():
            if isinstance(value, Mapping):
                item = dict(value)
                item.setdefault("name", name)
                entries.append(item)
            elif isinstance(value, (list, tuple)) and all(type(dim) is int for dim in value):
                entries.append({"name": name, "shape": value})
            else:
                item = {"name": name}
                for attr in ("shape", "dtype", "type"):
                    if hasattr(value, attr):
                        item[attr] = getattr(value, attr)
                entries.append(item)
        return entries
    if isinstance(raw, (str, bytes, bytearray, memoryview)):
        raise ValueError(f"Invalid Huixi {kind} port metadata")
    try:
        return list(raw)
    except TypeError as exc:
        raise ValueError(f"Invalid Huixi {kind} port metadata") from exc


def _normalize_ports(kind: str, raw: Any) -> tuple[Any, ...]:
    ports = []
    names: set[str] = set()
    for entry in _side_entries(kind, raw):
        if isinstance(entry, Mapping):
            name = entry.get("name")
            shape = entry.get("shape")
            dtype = entry.get("dtype", entry.get("type"))
        else:
            name = getattr(entry, "name", None)
            shape = getattr(entry, "shape", None)
            dtype = getattr(entry, "dtype", None) or getattr(entry, "type", None)
        port = _make_port(name, shape, dtype)
        if port.name in names:
            raise ValueError(f"Duplicate Huixi {kind} port {port.name!r}")
        names.add(port.name)
        ports.append(port)
    if not ports:
        raise ValueError(f"Huixi model must declare at least one {kind} port")
    return tuple(ports)


def _extract_side(handle: Any, kind: str) -> Any:
    method = getattr(handle, f"get_{kind}s", None)
    if callable(method):
        return method()
    for attr in (f"{kind}s", f"{kind}_specs", f"{kind}_info"):
        value = getattr(handle, attr, None)
        if value is not None:
            return value
    raise ValueError(f"Huixi model handle does not expose {kind} ports")


def _call_runtime(runtime: Any, model: Any) -> Any:
    operation = getattr(runtime, "load", None)
    if not callable(operation):
        operation = getattr(runtime, "open", None)
    if not callable(operation):
        raise RuntimeError(
            f"Huixi NPU runtime {runtime!r} exposes neither load() nor open(). {_guidance()}"
        )
    if getattr(model, "artifact_path", None) is not None:
        argument: Any = str(model.artifact_path)
    else:
        argument = model.onnx_bytes
    return operation(argument)


def _close_handle(handle: Any, runtime: Any) -> None:
    for attr in ("close", "release", "shutdown"):
        close = getattr(handle, attr, None)
        if callable(close):
            close()
            return
    for attr in ("release", "unload"):
        close = getattr(runtime, attr, None)
        if callable(close):
            close(handle)
            return


def _vendor_outputs(handle: Any, feeds: Mapping[str, Any], output_names: tuple[str, ...]) -> Any:
    operation = getattr(handle, "run", None)
    if not callable(operation):
        operation = getattr(handle, "infer", None)
    if not callable(operation):
        if callable(handle):
            operation = handle
        else:
            raise RuntimeError("Huixi model handle exposes no run() method")
    return operation(feeds)


def _coerce_outputs(raw: Any, output_names: tuple[str, ...], np: Any) -> dict[str, Any]:
    if isinstance(raw, Mapping):
        values = dict(raw)
    elif hasattr(raw, "outputs") and isinstance(raw.outputs, Mapping):
        values = dict(raw.outputs)
    elif isinstance(raw, (list, tuple)):
        if len(raw) != len(output_names):
            raise RuntimeError(
                f"Huixi inference returned {len(raw)} outputs, expected {len(output_names)}"
            )
        values = dict(zip(output_names, raw))
    elif len(output_names) == 1:
        values = {output_names[0]: raw}
    else:
        raise RuntimeError("Huixi inference did not return named outputs")
    if set(values) != set(output_names):
        raise RuntimeError(
            f"Huixi inference returned unexpected output names: {sorted(values)}; "
            f"expected {sorted(output_names)}"
        )
    return values


class HuixiBound:
    """Resident float32 buffers over one loaded Huixi model."""

    __slots__ = ("inputs", "outputs", "_session")

    def __init__(self, session: HuixiSession, inputs: dict[str, Any], outputs: dict[str, Any]):
        self._session = session
        self.inputs = inputs
        self.outputs = outputs

    def run(self) -> None:
        session = self._session
        session._ensure_open()
        import numpy as np

        feeds = {}
        for port in session._inputs:
            value = self.inputs[port.name]
            if value.shape != port.shape or value.dtype != np.float32:
                raise RuntimeError(f"Huixi bound input {port.name!r} has changed shape or dtype")
            feeds[port.name] = value
        raw = _vendor_outputs(session._handle, feeds, tuple(p.name for p in session._outputs))
        values = _coerce_outputs(raw, tuple(p.name for p in session._outputs), np)
        for port in session._outputs:
            value = np.asarray(values[port.name])
            if value.shape != port.shape or value.dtype.kind != "f":
                raise RuntimeError(
                    f"Unexpected Huixi output {port.name!r}: {value.shape}, {value.dtype}"
                )
            np.copyto(self.outputs[port.name], value)


class HuixiSession:
    """``InferenceSession`` over a loaded Huixi model handle."""

    def __init__(
        self,
        backend: HuixiBackend,
        runtime: Any,
        handle: Any,
        inputs: Sequence[Any],
        outputs: Sequence[Any],
        info: Mapping[str, Any],
    ) -> None:
        self._backend = backend
        self._runtime = runtime
        self._handle = handle
        self._inputs = tuple(inputs)
        self._outputs = tuple(outputs)
        self.info = dict(info)
        self._closed = False

    def _ensure_open(self) -> None:
        if self._closed or self._handle is None:
            raise RuntimeError("Huixi inference session is closed")

    def get_inputs(self) -> tuple[Any, ...]:
        self._ensure_open()
        return self._inputs

    def get_outputs(self) -> tuple[Any, ...]:
        self._ensure_open()
        return self._outputs

    def bind(self, shapes: Mapping[str, tuple[int, ...]]) -> HuixiBound:
        self._ensure_open()
        if shapes is not None and not isinstance(shapes, Mapping):
            raise TypeError("shapes must be a mapping of input names to shapes")
        requested = dict(shapes or {})
        known = {port.name for port in self._inputs}
        unknown = sorted(set(requested) - known)
        if unknown:
            raise ValueError(f"Unknown Huixi input shape(s): {', '.join(unknown)}")
        import numpy as np

        buffers = {}
        for port in self._inputs:
            shape = port.shape
            if port.name in requested:
                shape = _static_shape(requested[port.name], port.name)
            buffers[port.name] = np.zeros(shape, np.float32)
        outputs = {port.name: np.zeros(port.shape, np.float32) for port in self._outputs}
        return HuixiBound(self, buffers, outputs)

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            handle, self._handle = self._handle, None
            if handle is not None:
                _close_handle(handle, self._runtime)


class HuixiBackend:
    """Thin ``InferenceBackend`` adapter for the board's Huixi NPU SDK."""

    name = "huixi"

    def __init__(self, *, runtime_module: Any = None, **options: Any) -> None:
        if isinstance(runtime_module, (bytes, bytearray, memoryview)):
            raise ValueError("runtime_module must be a module, module name or Python file path")
        self.runtime_module = runtime_module
        self.options = dict(options)

    def describe(self) -> dict[str, Any]:
        return {
            "backend": self.name,
            "provider": "HuixiNPU",
            "formats": [".onnx", ".huixi", ".hxmodel", ".bin"],
            "dtypes": ["float32"],
        }

    def open(self, model: Any, options: Mapping[str, Any] | None = None) -> HuixiSession:
        opts = dict(self.options)
        if options:
            opts.update(options)
        override = opts.get("runtime_module", self.runtime_module)
        runtime = _resolve_runtime(override, os.environ.get(_RUNTIME_ENV))
        loaded = _call_runtime(runtime, model)
        if isinstance(loaded, tuple) and len(loaded) == 3:
            handle, raw_inputs, raw_outputs = loaded
            inputs = _normalize_ports("input", raw_inputs)
            outputs = _normalize_ports("output", raw_outputs)
        else:
            handle = loaded
            if handle is None:
                raise RuntimeError(f"Huixi NPU runtime did not return a loaded model. {_guidance()}")
            inputs = _normalize_ports("input", _extract_side(handle, "input"))
            outputs = _normalize_ports("output", _extract_side(handle, "output"))
        info: dict[str, Any] = {
            "backend": self.name,
            "provider": "HuixiNPU",
            "onnx_sha256": getattr(model, "onnx_sha256", None),
        }
        resource_id = getattr(model, "resource_id", None)
        if resource_id:
            info["resource_id"] = resource_id
        runtime_name = getattr(runtime, "__name__", type(runtime).__name__)
        if runtime_name:
            info["runtime"] = runtime_name
        return HuixiSession(self, runtime, handle, inputs, outputs, info)


def create_backend(**options: Any) -> HuixiBackend:
    return HuixiBackend(**options)


create_huixi_backend = create_backend


__all__ = ["HuixiBackend", "HuixiBound", "HuixiSession", "create_backend", "create_huixi_backend"]
