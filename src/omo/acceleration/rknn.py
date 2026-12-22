"""Rockchip RKNNLite driver, adapted from botlab-python #49 for OMO controllers."""

from __future__ import annotations

import ctypes
import sys
from contextlib import contextmanager
from pathlib import Path

from botlab.compat import zip


# rknn_input and rknn_output of the vendor's rknn_api.h. Zero is float32 for `type`.
class _Input(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("buf", ctypes.c_void_p), ("size", ctypes.c_uint32),
                ("pass_through", ctypes.c_uint8), ("type", ctypes.c_int), ("fmt", ctypes.c_int)]


class _Output(ctypes.Structure):
    _fields_ = [("want_float", ctypes.c_uint8), ("is_prealloc", ctypes.c_uint8),
                ("index", ctypes.c_uint32), ("buf", ctypes.c_void_p), ("size", ctypes.c_uint32)]


class _Handle:
    """One loaded model: what every binding of it is made of."""

    def __init__(self, runtime, inputs, outputs, formats, nhwc_outputs, lib, context):
        self.runtime = runtime
        self.inputs, self.outputs = inputs, outputs
        self.formats, self.nhwc_outputs = formats, nhwc_outputs
        self.lib, self.context = lib, context


class _Calls:
    """One inference through librknnrt itself, on buffers that live as long as this binding.

    RKNNLite.inference() describes and converts every tensor again on each call. For a small
    policy that costs more than the NPU run, on a core the controller also needs.

    Every ``RknnBackend.bind`` makes one of its own: a session is shared by resource id, and two
    nodes running the same model feed different constants into it, so no buffer is shared. The
    vendor calls take the buffers again each time (``rknn_inputs_set``); that costs at startup.
    """

    def __init__(self, handle: _Handle):
        import numpy as np

        self._handle = handle
        # A separate object, so these signatures do not reach the vendor package's own calls.
        size, pointer = ctypes.c_uint32, ctypes.c_void_p
        self._calls = []  # (the function, its name for the error)
        for name, args in (("inputs_set", (size, pointer)), ("run", (pointer,)),
                           ("outputs_get", (size, pointer, pointer)), ("outputs_release", (size, pointer))):
            call = getattr(handle.lib, "rknn_" + name)
            call.argtypes, call.restype = (ctypes.c_uint64, *args), ctypes.c_int
            self._calls.append((call, name))
        inputs, outputs, formats = handle.inputs, handle.outputs, handle.formats

        def buffers(ports, nhwc):
            views, native = [], []
            for port, last in zip(ports, nhwc, strict=True):
                shape = port["shape"]
                last = last and len(shape) == 4
                buffer = np.zeros([shape[i] for i in (0, 2, 3, 1)] if last else shape, np.float32)
                native.append(buffer)
                views.append(buffer.transpose(0, 3, 1, 2) if last else buffer)
            return views, native

        views, self._sources = buffers(inputs, [fmt == "nhwc" for fmt in formats])
        self.inputs = dict(zip((port["name"] for port in inputs), views, strict=True))
        views, self._targets = buffers(outputs, handle.nhwc_outputs)
        self.outputs = dict(zip((port["name"] for port in outputs), views, strict=True))
        self._in = (_Input * len(inputs))(*(
            _Input(i, buffer.ctypes.data, buffer.nbytes, 0, 0, int(fmt == "nhwc"))
            for i, (buffer, fmt) in enumerate(zip(self._sources, formats, strict=True))))
        self._out = (_Output * len(outputs))(*(
            _Output(1, 1, i, buffer.ctypes.data, buffer.nbytes)
            for i, buffer in enumerate(self._targets)))
        self._arguments = [(len(self._in), self._in), (None,), (len(self._out), self._out, None),
                           (len(self._out), self._out)]

    def run(self):
        """One inference over this binding's buffers: four calls, nothing looked up or built."""
        context = self._handle.context
        if self._handle.runtime is None:
            raise RuntimeError("RKNN model is closed")
        for (call, name), arguments in zip(self._calls, self._arguments, strict=True):
            status = call(context, *arguments)
            if status != 0:
                raise RuntimeError(f"RKNN {name} failed with code {status}")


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
            library, context = getattr(rt, "lib", None), getattr(rt, "context", None)
            path = getattr(library, "_name", None)
            if not isinstance(path, str) or type(context) is not int or not context:
                raise RuntimeError("RKNN runtime does not expose its library and context")
            n_in, n_out = rt.get_in_out_num()
            inputs, nhwc_inputs = _ports(rt, n_in, output=False)
            outputs, nhwc_outputs = _ports(rt, n_out, output=True)
            formats = ["nhwc" if native else self.data_format for native in nhwc_inputs]
            # A separate object, so these signatures do not reach the vendor package's own calls.
            handle = _Handle(runtime, inputs, outputs, formats, nhwc_outputs, ctypes.CDLL(path), context)
            return handle, inputs, outputs
        except BaseException:
            runtime.release()
            raise

    def bind(self, handle: _Handle) -> _Calls:
        """This caller's own resident buffers over the model's ports, and their run."""
        if handle.runtime is None:
            raise RuntimeError("RKNN model is closed")
        return _Calls(handle)

    def close(self, handle: _Handle) -> None:
        if handle.runtime is not None:
            runtime, handle.runtime = handle.runtime, None
            runtime.release()


def create_backend(**options) -> RknnBackend:
    return RknnBackend(**options)
