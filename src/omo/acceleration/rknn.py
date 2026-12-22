"""Rockchip RKNNLite driver, adapted from botlab-python #49 for OMO controllers."""

from __future__ import annotations

import ctypes
import math
import sys
import weakref
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from botlab.compat import zip

# The structures and the calls below are librknnrt's rknn_api.h as scripts/install_board.py pins it:
# airockchip/rknn-toolkit2, tag v2.5.0, rknpu2/runtime/Linux/librknn_api/include/rknn_api.h — the release
# whose librknnrt.so the installer downloads and ~/.omo/npu keeps. The field lists are the same since
# v1.6.0. The header packs nothing: every member sits at its natural alignment (the enums are an int),
# so on aarch64 as on x86-64, rknn_tensor_attr is 376 bytes and rknn_tensor_mem 40.

#: ``rknn_tensor_attr``: index, n_dims, dims[16], name[256], n_elems, size, fmt, type, qnt_type, fl, zp,
#: scale, w_stride, size_with_stride, pass_through, h_stride.
_ATTR_FIELDS = (
    ("index", ctypes.c_uint32), ("n_dims", ctypes.c_uint32), ("dims", ctypes.c_uint32 * 16),
    ("name", ctypes.c_char * 256), ("n_elems", ctypes.c_uint32), ("size", ctypes.c_uint32),
    ("fmt", ctypes.c_uint32), ("type", ctypes.c_uint32), ("qnt_type", ctypes.c_uint32),
    ("fl", ctypes.c_int8), ("zp", ctypes.c_int32), ("scale", ctypes.c_float),
    ("w_stride", ctypes.c_uint32), ("size_with_stride", ctypes.c_uint32),
    ("pass_through", ctypes.c_uint8), ("h_stride", ctypes.c_uint32),
)
#: ``rknn_tensor_mem``: virt_addr, phys_addr, fd, offset, size, flags, priv_data.
_MEM_FIELDS = (
    ("virt_addr", ctypes.c_void_p), ("phys_addr", ctypes.c_uint64), ("fd", ctypes.c_int32),
    ("offset", ctypes.c_int32), ("size", ctypes.c_uint32), ("flags", ctypes.c_uint32),
    ("priv_data", ctypes.c_void_p),
)
#: ``rknn_input_output_num``: n_input, n_output.
_COUNT_FIELDS = (("n_input", ctypes.c_uint32), ("n_output", ctypes.c_uint32))


class _Attr(ctypes.Structure):
    _fields_ = _ATTR_FIELDS


class _Mem(ctypes.Structure):
    _fields_ = _MEM_FIELDS


class _Counts(ctypes.Structure):
    _fields_ = _COUNT_FIELDS


# rknn_query_cmd
_IN_OUT_NUM, _OUTPUT_ATTR = 0, 2
_NATIVE_INPUT_ATTR = 8
# rknn_tensor_format
_NCHW, _NHWC = 0, 1
# rknn_tensor_type, and what a controller's float32 becomes in the NPU's memory.
_FLOAT32, _FLOAT16, _INT8 = 0, 1, 2
_NATIVE = {_FLOAT32: np.float32, _FLOAT16: np.float16, _INT8: np.int8}
_TYPE_NAMES = ("float32", "float16", "int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "bool",
               "int4", "bfloat16")
# rknn_tensor_qnt_type
_QNT_DFP, _QNT_AFFINE = 1, 2


def _type_name(code: int) -> str:
    return _TYPE_NAMES[code] if code < len(_TYPE_NAMES) else f"type {code}"


class _Handle:
    """One loaded model: what every binding of it is made of, and the vendor calls on a library
    object of OMO's own, so the signatures reach none of the vendor package's calls."""

    def __init__(self, runtime, lib, context):
        self.runtime = runtime
        self.lib, self.context = lib, context
        self.inputs, self.outputs = [], []  # the ports as the controller sees them (NCHW)
        self.read, self.written = [], []  # how each input is read by the NPU, how each output is written
        self.bindings = weakref.WeakSet()  # the bindings alive: their memory goes before the model
        self.serial = 0  # counts bindings: a number keeps no binding alive
        self.current = None  # the serial of the binding whose memory the context runs on
        u32, pointer = ctypes.c_uint32, ctypes.c_void_p
        mem, attr = ctypes.POINTER(_Mem), ctypes.POINTER(_Attr)
        for name, arguments, result in (
            ("query", (u32, pointer, u32), ctypes.c_int), ("create_mem", (u32,), mem),
            ("set_io_mem", (mem, attr), ctypes.c_int), ("run", (pointer,), ctypes.c_int),
            ("destroy_mem", (mem,), ctypes.c_int),
        ):
            call = getattr(lib, "rknn_" + name, None)
            if not callable(call):
                raise RuntimeError(f"RKNN runtime does not expose rknn_{name}")
            call.argtypes, call.restype = (ctypes.c_uint64, *arguments), result
            setattr(self, name, call)


def _query(handle: _Handle, command: int, index: int) -> _Attr:
    attr = _Attr()
    attr.index = index
    status = handle.query(handle.context, command, ctypes.byref(attr), ctypes.sizeof(_Attr))
    if status != 0:
        raise RuntimeError(f"RKNN query {command} of tensor {index} failed with code {status}")
    return attr


def _counts(handle: _Handle) -> tuple[int, int]:
    counts = _Counts()
    status = handle.query(handle.context, _IN_OUT_NUM, ctypes.byref(counts), ctypes.sizeof(_Counts))
    if status != 0:
        raise RuntimeError(f"RKNN query of the input and output counts failed with code {status}")
    if not counts.n_input or not counts.n_output:
        raise ValueError("RKNN model must have input and output ports")
    return counts.n_input, counts.n_output


def _shape(name: str, attr: _Attr) -> list[int]:
    dims = [int(d) for d in attr.dims[:attr.n_dims]]
    if not dims or len(dims) != attr.n_dims or min(dims) < 1:
        raise ValueError(f"RKNN port {name!r} requires static positive dimensions")
    # RKNN tensor format 0 = NCHW, 1 = NHWC. The controller sees NCHW.
    if len(dims) == 4 and attr.fmt not in (_NCHW, _NHWC):
        raise ValueError(f"Unsupported RKNN tensor layout for {name!r}")
    return [dims[0], dims[3], dims[1], dims[2]] if len(dims) == 4 and attr.fmt == _NHWC else dims


def _ports(handle: _Handle, count: int, *, command: int) -> tuple[list[dict], list[_Attr]]:
    """The ports of one side as the controller sees them, with the attributes they were read from."""
    ports, attrs = [], []
    names = set()
    for i in range(count):
        attr = _query(handle, command, i)
        name = attr.name.decode("utf-8").rstrip("\0")
        if not name or name in names:
            raise ValueError(f"Invalid or duplicate RKNN port name {name!r}")
        names.add(name)
        ports.append({"name": name, "dtype": "float32", "shape": _shape(name, attr)})
        attrs.append(attr)
    return ports, attrs


def _read_as(name: str, native: _Attr) -> tuple[tuple, bool, tuple | None]:
    """How the NPU reads one input: the shape of its memory as an array of the native type,
    whether that is NHWC (the controller's NCHW buffer is then copied in transposed), and what
    quantizes it. An NHWC tensor's width is padded to ``w_stride`` elements — the one padding the
    native layout has (rknn_api.h); any other is refused, not guessed."""
    dims = tuple(native.dims[:native.n_dims])
    transposed = native.n_dims == 4 and native.fmt == _NHWC
    if transposed:
        memory = (dims[0], dims[1], native.w_stride or dims[2], dims[3])
    else:
        memory = dims[:-1] + (native.w_stride or dims[-1],)
    if native.type not in _NATIVE:
        raise ValueError(
            f"RKNN input {name!r} is {_type_name(native.type)} as the NPU reads it: "
            "the controller feeds float32, float16 and quantized int8 inputs"
        )
    needed = int(np.prod(memory)) * np.dtype(_NATIVE[native.type]).itemsize
    if needed != native.size_with_stride:
        raise ValueError(
            f"RKNN input {name!r} is laid out by the NPU as {memory} of {_type_name(native.type)}, "
            f"{needed} bytes, where it says {native.size_with_stride}: the controller cannot feed it"
        )
    quantize = None
    if native.type == _INT8:
        if native.qnt_type == _QNT_DFP:
            quantize = (float(2.0 ** native.fl), 0.0)
        elif native.qnt_type == _QNT_AFFINE and math.isfinite(native.scale) and native.scale != 0.0:
            quantize = (1.0 / native.scale, float(native.zp))
        else:
            raise ValueError(f"RKNN input {name!r} is int8 as the NPU reads it, without a scale to quantize by")
    native.pass_through = 1  # the memory holds the native type and layout: nothing is converted there
    return memory, transposed, quantize


def _written_as(name: str, shape: list[int], attr: _Attr) -> tuple[int, tuple, bool]:
    """How the NPU writes one output: as float32 in the declared layout — what ``want_float`` gave —
    into memory the size of that or of the native tensor, whichever is larger (rknn_api.h: a modified
    type is allocated by its size). The array is shown as NCHW by a transpose when declared NHWC."""
    dims = tuple(attr.dims[:attr.n_dims])
    if attr.n_elems != int(np.prod(shape)):
        raise ValueError(f"RKNN output {name!r} has {attr.n_elems} values, the port {int(np.prod(shape))}")
    attr.type, attr.pass_through = _FLOAT32, 0
    return max(attr.n_elems * 4, attr.size_with_stride), dims, attr.n_dims == 4 and attr.fmt == _NHWC


def _memory(mem, size: int, dtype) -> np.ndarray:
    """The NPU's buffer as an array. It is this binding's, and is not touched after close."""
    if not mem.contents.virt_addr or mem.contents.size < size:
        raise RuntimeError("RKNN create_mem returned no memory of the size asked for")
    raw = ctypes.cast(mem.contents.virt_addr, ctypes.POINTER(ctypes.c_uint8))
    return np.ctypeslib.as_array(raw, (size,)).view(dtype)


class _Calls:
    """One inference on memory bound to the model once, through librknnrt's zero-copy calls.

    RKNNLite.inference() describes and converts every tensor again on each call; for a small policy
    that costs more than the NPU run, on a core the controller also needs. So do
    ``rknn_inputs_set`` and ``rknn_outputs_get``: here the memory of every port is made with
    ``rknn_create_mem`` and bound with ``rknn_set_io_mem``, once per binding, and a run writes the
    inputs into that memory as the NPU reads them (float16 for an fp16 model, NHWC with the width
    stride of a 4-D input) and calls ``rknn_run``. The outputs are read straight from their memory as
    float32 in the declared layout: the NPU converts them, as ``want_float`` did, and what is not
    finite stays so for the caller's checks. No cache is synced by hand: the context was made with no
    flag that leaves that to the caller (rknn_api.h, RKNN_FLAG_DISABLE_FLUSH_*_MEM_CACHE).

    Every ``RknnBackend.bind`` makes one of its own: a session is shared by resource id, and two
    nodes running the same model feed different constants into it, so no buffer is shared. The
    context runs on the memory bound last: a binding whose sibling ran since binds its own again.

    The arrays are this binding's to hand out and no others': the NPU's memory goes back with
    ``rknn_destroy_mem`` when the binding is dropped or the model closed, and is not read after.
    """

    def __init__(self, handle: _Handle):
        self._handle, self._mems = handle, []
        handle.serial = self._serial = handle.serial + 1
        self._bound = []  # (memory, attribute) in the order bound
        self._pack = []  # (where the NPU reads, the controller's buffer as the NPU's order, quantization)
        self.inputs, self.outputs = {}, {}
        try:
            for port, native, plan in zip(handle.inputs, handle.natives, handle.read, strict=True):
                self._input(port, native, plan)
            for port, attr, plan in zip(handle.outputs, handle.declared, handle.written, strict=True):
                self._output(port, attr, plan)
            self._attach()
        except BaseException:
            self.close()
            raise
        handle.bindings.add(self)

    def _alloc(self, attr, size):
        mem = self._handle.create_mem(self._handle.context, size)
        if not mem:
            raise RuntimeError("RKNN create_mem returned no memory")
        self._mems.append(mem)
        self._bound.append((mem, attr))
        return mem

    def _input(self, port, native, plan):
        memory, transposed, quantize = plan
        where = _memory(self._alloc(native, native.size_with_stride), native.size_with_stride,
                        _NATIVE[native.type]).reshape(memory)
        where = where[:, :, :native.dims[2], :] if transposed else where[..., :native.dims[native.n_dims - 1]]
        buffer = np.zeros(port["shape"], np.float32)  # the controller's: NCHW
        self.inputs[port["name"]] = buffer
        self._pack.append((where, buffer.transpose(0, 2, 3, 1) if transposed else buffer, quantize))

    def _output(self, port, attr, plan):
        size, physical, transposed = plan
        where = _memory(self._alloc(attr, size), size, np.float32)
        where[:] = 0
        where = where.reshape(physical)
        self.outputs[port["name"]] = where.transpose(0, 3, 1, 2) if transposed else where

    def _attach(self):
        """Bind this binding's memory to the context, the zero-copy way. After a failure no binding
        is assumed to be the context's: each binds its own again before it runs."""
        handle = self._handle
        handle.current = None
        for mem, attr in self._bound:
            status = handle.set_io_mem(handle.context, mem, ctypes.byref(attr))
            if status != 0:
                raise RuntimeError(f"RKNN set_io_mem failed with code {status}")
        handle.current = self._serial

    def run(self):
        """One inference over this binding's buffers: the inputs in, one vendor call, the outputs out."""
        handle = self._handle
        if handle.runtime is None:
            raise RuntimeError("RKNN model is closed")
        if handle.current != self._serial:
            self._attach()
        for where, buffer, quantize in self._pack:
            if quantize is None:
                where[...] = buffer
            else:
                values = np.rint(buffer * quantize[0]) + quantize[1]
                where[...] = np.clip(values, -128, 127).astype(np.int8)
        status = handle.run(handle.context, None)
        if status != 0:
            raise RuntimeError(f"RKNN run failed with code {status}")

    def close(self):
        """The NPU's memory back, once. Closing the model does it for every binding still alive."""
        handle, mems = self._handle, self._mems
        self._mems = []
        if handle.current == self._serial:
            handle.current = None
        failed = 0
        while mems:
            status = handle.destroy_mem(handle.context, mems.pop())
            failed = failed or status
        if failed:
            raise RuntimeError(f"RKNN destroy_mem failed with code {failed}")

    def __del__(self):
        if self._mems:
            self.close()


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
        #: Accepted as before, and named in ``describe``: a bound input is laid out as the NPU reads
        #: it whatever this says, and shown to the controller as NCHW.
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
            library, context = getattr(rt, "lib", None), getattr(rt, "context", None)
            path = getattr(library, "_name", None)
            if not isinstance(path, str) or type(context) is not int or not context:
                raise RuntimeError("RKNN runtime does not expose its library and context")
            # A separate object, so these signatures do not reach the vendor package's own calls.
            handle = _Handle(runtime, ctypes.CDLL(path), context)
            n_in, n_out = _counts(handle)
            # The zero-copy flow of the runtime's C API reference: the inputs as the NPU reads them,
            # the outputs as the model declares them.
            handle.inputs, handle.natives = _ports(handle, n_in, command=_NATIVE_INPUT_ATTR)
            handle.outputs, handle.declared = _ports(handle, n_out, command=_OUTPUT_ATTR)
            handle.read = [_read_as(port["name"], attr) for port, attr in zip(handle.inputs, handle.natives, strict=True)]
            handle.written = [_written_as(port["name"], port["shape"], attr)
                              for port, attr in zip(handle.outputs, handle.declared, strict=True)]
            return handle, handle.inputs, handle.outputs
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
            try:
                for bound in list(handle.bindings):
                    bound.close()
            finally:
                runtime.release()


def create_backend(**options) -> RknnBackend:
    return RknnBackend(**options)
