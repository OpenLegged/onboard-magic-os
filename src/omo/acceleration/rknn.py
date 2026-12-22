"""Rockchip RKNNLite driver, adapted from botlab-python #49 for OMO controllers."""

from __future__ import annotations

import ctypes
import sys
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from botlab.compat import zip


@dataclass
class _Handle:
    runtime: Any
    inputs: list[dict]
    outputs: list[dict]
    formats: list[str]
    nhwc_outputs: list[bool]


def _ports(runtime, count, *, output):
    ports, nhwc = [], []
    names = set()
    for i in range(count):
        attr = runtime.get_tensor_attr(i, is_output=output)
        name = attr.name
        if isinstance(name, (bytes, bytearray)):
            name = name.decode("utf-8").rstrip("\0")
        if not isinstance(name, str) or not name or name in names:
            raise ValueError(f"Invalid or duplicate RKNN port name {name!r}")
        names.add(name)
        dims = [int(d) for d in attr.dims[:attr.n_dims]]
        if not dims or len(dims) != attr.n_dims or min(dims) < 1:
            raise ValueError(f"RKNN port {name!r} requires static positive dimensions")
        # RKNN tensor format 0 = NCHW, 1 = NHWC. The controller sees NCHW.
        if len(dims) == 4 and getattr(attr, "fmt", None) not in (0, 1):
            raise ValueError(f"Unsupported RKNN tensor layout for {name!r}")
        transpose = len(dims) == 4 and attr.fmt == 1
        if transpose:
            dims = [dims[0], dims[3], dims[1], dims[2]]
        nhwc.append(transpose)
        ports.append({"name": name, "dtype": "float32", "shape": dims})
    if not ports:
        raise ValueError("RKNN model must have input and output ports")
    return ports, nhwc


@contextmanager
def _installed_runtime():
    """RKNNLite only looks in /usr/lib, where board images often keep an old librknnrt.
    Use the matching one the installer placed under ~/.omo/npu, without touching the system."""
    from .auto import npu_home

    packages, library = npu_home() / "runtime", npu_home() / "lib" / "librknnrt.so"
    if packages.is_dir() and str(packages) not in sys.path:
        sys.path.append(str(packages))
    if not library.is_file():
        yield
        return
    original = ctypes.CDLL

    class Library(original):
        def __init__(self, name, *args, **kwargs):
            if str(name).endswith("librknnrt.so"):
                name = str(library)
            super().__init__(name, *args, **kwargs)

    ctypes.CDLL = Library
    try:
        yield
    finally:
        ctypes.CDLL = original


class RknnBackend:
    def __init__(self, *, core_mask: int = 0, data_format: str = "nchw"):
        if type(core_mask) is not int or not 0 <= core_mask <= 7:
            raise ValueError("RKNN core_mask must be an integer between 0 and 7")
        if data_format not in ("nchw", "nhwc"):
            raise ValueError("RKNN data_format must be 'nchw' or 'nhwc'")
        self.core_mask = core_mask
        self.data_format = data_format

    def describe(self):
        return {
            "backend": "rknn", "provider": "RKNNLiteNPU", "formats": [".rknn"],
            "core_mask": self.core_mask, "data_format": self.data_format, "dtypes": ["float32"],
        }

    def load(self, path: Path):
        with _installed_runtime():
            return self._load(path)

    def _load(self, path: Path):
        try:
            from rknnlite.api import RKNNLite
        except (ImportError, OSError) as exc:
            raise RuntimeError("RKNN requires rknn-toolkit-lite2 and librknnrt on this board") from exc

        runtime = RKNNLite(verbose=False)
        try:
            status = runtime.load_rknn(str(path))
            if status != 0:
                raise RuntimeError(f"RKNN load_rknn failed with code {status}")
            status = runtime.init_runtime(core_mask=self.core_mask)
            if status != 0:
                raise RuntimeError(f"RKNN init_runtime failed with code {status}")
            rt = getattr(runtime, "rknn_runtime", None)
            if not all(callable(getattr(rt, f, None)) for f in ("get_in_out_num", "get_tensor_attr")):
                raise RuntimeError("RKNN runtime does not expose tensor metadata")
            n_in, n_out = rt.get_in_out_num()
            inputs, nhwc_inputs = _ports(rt, n_in, output=False)
            outputs, nhwc_outputs = _ports(rt, n_out, output=True)
            formats = ["nhwc" if native else self.data_format for native in nhwc_inputs]
            return _Handle(runtime, inputs, outputs, formats, nhwc_outputs), inputs, outputs
        except BaseException:
            runtime.release()
            raise

    def infer(self, handle: _Handle, inputs):
        import numpy as np

        if handle.runtime is None:
            raise RuntimeError("RKNN model is closed")
        ordered = []
        for port, fmt in zip(handle.inputs, handle.formats, strict=True):
            name = port["name"]
            value = np.asarray(inputs[name], dtype=np.float32)
            if value.shape != tuple(port["shape"]):
                raise ValueError(f"Unexpected RKNN input shape for {name!r}: {value.shape}")
            if value.ndim == 4 and fmt == "nhwc":
                value = value.transpose(0, 2, 3, 1)
            ordered.append(np.ascontiguousarray(value))

        # RKNNLite rewrites this list in place. Reusing it fails every call after the first.
        raw = handle.runtime.inference(inputs=ordered, data_format=list(handle.formats))
        if raw is None or len(raw) != len(handle.outputs):
            raise RuntimeError("RKNN inference returned an unexpected output count")
        result = {}
        for port, array, nhwc in zip(handle.outputs, raw, handle.nhwc_outputs, strict=True):
            name = port["name"]
            value = np.asarray(array)
            if nhwc and value.ndim == 4:
                value = value.transpose(0, 3, 1, 2)
            if value.shape != tuple(port["shape"]) or value.dtype.kind != "f":
                raise RuntimeError(f"Unexpected RKNN output {name!r}: {value.shape}, {value.dtype}")
            result[name] = np.ascontiguousarray(value, dtype=np.float32)
        return result

    def close(self, handle: _Handle) -> None:
        if handle.runtime is not None:
            runtime, handle.runtime = handle.runtime, None
            runtime.release()


def create_backend(**options) -> RknnBackend:
    return RknnBackend(**options)
