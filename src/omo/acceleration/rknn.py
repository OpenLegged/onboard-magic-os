"""Rockchip RKNNLite driver, adapted from botlab-python #49 for OMO controllers."""

from __future__ import annotations

import ctypes
import sys
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from botlab.compat import zip


# rknn_input and rknn_output of the vendor's rknn_api.h. Zero is float32 for `type`.
class _Input(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("buf", ctypes.c_void_p), ("size", ctypes.c_uint32),
                ("pass_through", ctypes.c_uint8), ("type", ctypes.c_int), ("fmt", ctypes.c_int)]


class _Output(ctypes.Structure):
    _fields_ = [("want_float", ctypes.c_uint8), ("is_prealloc", ctypes.c_uint8),
                ("index", ctypes.c_uint32), ("buf", ctypes.c_void_p), ("size", ctypes.c_uint32)]


class _Calls:
    """One inference through librknnrt itself, on buffers that live as long as the model.

    RKNNLite.inference() describes and converts every tensor again on each call. For a small
    policy that costs more than the NPU run, on a core the controller also needs."""

    def __init__(self, runtime, inputs, outputs, formats, nhwc_outputs):
        import numpy as np

        library, context = getattr(runtime, "lib", None), getattr(runtime, "context", None)
        path = getattr(library, "_name", None)
        if not isinstance(path, str) or type(context) is not int or not context:
            raise RuntimeError("RKNN runtime does not expose its library and context")
        # A separate object, so these signatures do not reach the vendor package's own calls.
        self._lib = ctypes.CDLL(path)
        size, pointer = ctypes.c_uint32, ctypes.c_void_p
        for name, args in (("inputs_set", (size, pointer)), ("run", (pointer,)),
                           ("outputs_get", (size, pointer, pointer)), ("outputs_release", (size, pointer))):
            call = getattr(self._lib, "rknn_" + name)
            call.argtypes, call.restype = (ctypes.c_uint64, *args), ctypes.c_int
        self._context = context

        def buffers(ports, nhwc):
            views, native = [], []
            for port, last in zip(ports, nhwc, strict=True):
                shape = port["shape"]
                last = last and len(shape) == 4
                buffer = np.zeros([shape[i] for i in (0, 2, 3, 1)] if last else shape, np.float32)
                native.append(buffer)
                views.append(buffer.transpose(0, 3, 1, 2) if last else buffer)
            return views, native

        self.inputs, self._sources = buffers(inputs, [fmt == "nhwc" for fmt in formats])
        self.outputs, self._targets = buffers(outputs, nhwc_outputs)
        self._in = (_Input * len(inputs))(*(
            _Input(i, buffer.ctypes.data, buffer.nbytes, 0, 0, int(fmt == "nhwc"))
            for i, (buffer, fmt) in enumerate(zip(self._sources, formats, strict=True))))
        self._out = (_Output * len(outputs))(*(
            _Output(1, 1, i, buffer.ctypes.data, buffer.nbytes)
            for i, buffer in enumerate(self._targets)))

    def _check(self, name, *args):
        status = getattr(self._lib, "rknn_" + name)(self._context, *args)
        if status != 0:
            raise RuntimeError(f"RKNN {name} failed with code {status}")

    def run(self):
        self._check("inputs_set", len(self._in), self._in)
        self._check("run", None)
        self._check("outputs_get", len(self._out), self._out, None)
        self._check("outputs_release", len(self._out), self._out)


@dataclass
class _Handle:
    runtime: Any
    inputs: list[dict]
    outputs: list[dict]
    calls: _Calls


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
            calls = _Calls(rt, inputs, outputs, formats, nhwc_outputs)
            return _Handle(runtime, inputs, outputs, calls), inputs, outputs
        except BaseException:
            runtime.release()
            raise

    def infer(self, handle: _Handle, inputs):
        import numpy as np

        if handle.runtime is None:
            raise RuntimeError("RKNN model is closed")
        for port, target in zip(handle.inputs, handle.calls.inputs, strict=True):
            name = port["name"]
            value = np.asarray(inputs[name], dtype=np.float32)
            # Checked first, because copying would broadcast a smaller array without an error.
            if value.shape != target.shape:
                raise ValueError(f"Unexpected RKNN input shape for {name!r}: {value.shape}")
            np.copyto(target, value)
        handle.calls.run()
        return {port["name"]: np.array(value, order="C")
                for port, value in zip(handle.outputs, handle.calls.outputs, strict=True)}

    def close(self, handle: _Handle) -> None:
        if handle.runtime is not None:
            runtime, handle.runtime = handle.runtime, None
            runtime.release()


def create_backend(**options) -> RknnBackend:
    return RknnBackend(**options)
