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


# rknn_input and rknn_output of the vendor's rknn_api.h. Zero is float32 for `type`.
class _Input(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("buf", ctypes.c_void_p), ("size", ctypes.c_uint32),
                ("pass_through", ctypes.c_uint8), ("type", ctypes.c_int), ("fmt", ctypes.c_int)]


class _Output(ctypes.Structure):
    _fields_ = [("want_float", ctypes.c_uint8), ("is_prealloc", ctypes.c_uint8),
                ("index", ctypes.c_uint32), ("buf", ctypes.c_void_p), ("size", ctypes.c_uint32)]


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


class _Attr(ctypes.Structure):
    _fields_ = _ATTR_FIELDS


class _Mem(ctypes.Structure):
    _fields_ = _MEM_FIELDS


# rknn_query_cmd
_INPUT_ATTR, _OUTPUT_ATTR, _NATIVE_INPUT_ATTR, _NATIVE_OUTPUT_ATTR = 1, 2, 8, 9
# rknn_tensor_format
_NCHW, _NHWC, _NC1HWC2 = 0, 1, 2
_FORMATS = {_NCHW: "NCHW", _NHWC: "NHWC", _NC1HWC2: "NC1HWC2"}
# rknn_tensor_type, and what a controller's float32 becomes in the NPU's memory.
_FLOAT32, _FLOAT16, _INT8 = 0, 1, 2
_NATIVE = {_FLOAT32: np.float32, _FLOAT16: np.float16, _INT8: np.int8}
_TYPE_NAMES = ("float32", "float16", "int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "bool",
               "int4", "bfloat16")
# rknn_tensor_qnt_type
_QNT_DFP, _QNT_AFFINE = 1, 2
#: How close the zero-copy outputs must be to the ordinary calls' on the same input at binding.
_CLOSE = dict(rtol=1e-6, atol=0.0, equal_nan=True)  # value for value
_ZERO_COPY = ("query", "create_mem", "set_io_mem", "destroy_mem")


def _type_name(code: int) -> str:
    return _TYPE_NAMES[code] if code < len(_TYPE_NAMES) else f"type {code}"


class _Unsupported(Exception):
    """An input the controller cannot lay out as the NPU reads it: the runtime converts that one."""


def _note(handle, message: str) -> None:
    """A line in the run's log: a binding that does not run zero-copy, or not altogether, says why."""
    print(f"omo-rknn: {handle.name}: {message}", file=sys.stderr, flush=True)


class _Handle:
    """One loaded model: what every binding of it is made of, and the vendor calls on a library
    object of OMO's own, so the signatures reach none of the vendor package's calls."""

    def __init__(self, runtime, lib, context, name):
        self.runtime, self.lib, self.context, self.name = runtime, lib, context, name
        self.inputs, self.outputs = [], []  # the ports as the controller sees them (NCHW)
        self.nhwc_inputs, self.nhwc_outputs = [], []  # which 4-D ports the model declares NHWC
        self.attrs = None  # every port's attributes, once queried
        self.bindings = weakref.WeakSet()  # the zero-copy bindings alive: their memory goes before the model
        self.serial = 0  # counts bindings: a number keeps no binding alive
        self.current = None  # the serial of the binding whose memory the context runs on
        self.refused = None  # why this model runs the ordinary calls, once a binding found it
        self.parked = []  # bindings whose memory the context still runs on, kept until the model closes
        self.closing = False
        self.zero = {}  # the zero-copy calls the library has, by name
        u32, pointer = ctypes.c_uint32, ctypes.c_void_p
        mem, attr = ctypes.POINTER(_Mem), ctypes.POINTER(_Attr)
        ordinary = (("inputs_set", (u32, pointer)), ("run", (pointer,)), ("outputs_get", (u32, pointer, pointer)),
                    ("outputs_release", (u32, pointer)))
        zero = (("query", (u32, pointer, u32)), ("create_mem", (u32,)), ("set_io_mem", (mem, attr)),
                ("destroy_mem", (mem,)))
        for name, arguments in ordinary:
            call = getattr(lib, "rknn_" + name, None)
            if not callable(call):
                raise RuntimeError(f"RKNN runtime does not expose rknn_{name}")
            call.argtypes, call.restype = (ctypes.c_uint64, *arguments), ctypes.c_int
            setattr(self, name, call)
        for name, arguments in zero:
            call = getattr(lib, "rknn_" + name, None)
            if callable(call):  # an older library has none: its models run the ordinary calls
                call.argtypes, call.restype = (ctypes.c_uint64, *arguments), (
                    mem if name == "create_mem" else ctypes.c_int)
                self.zero[name] = call


def _query(handle: _Handle, command: int, index: int) -> _Attr:
    attr = _Attr()
    attr.index = index
    status = handle.zero["query"](handle.context, command, ctypes.byref(attr), ctypes.sizeof(_Attr))
    if status != 0:
        raise RuntimeError(f"RKNN query {command} of tensor {index} failed with code {status}")
    return attr


def _copy(attr: _Attr) -> _Attr:
    other = _Attr()
    ctypes.memmove(ctypes.byref(other), ctypes.byref(attr), ctypes.sizeof(_Attr))
    return other


def _attributes(handle: _Handle):
    """Every port's attributes as the runtime states them: each input as the model declares it and
    as the NPU reads it, each output as declared and as the NPU writes it. Queried once per model."""
    if handle.attrs is None:
        ins, outs = range(len(handle.inputs)), range(len(handle.outputs))
        handle.attrs = ([_query(handle, _INPUT_ATTR, i) for i in ins], [_query(handle, _NATIVE_INPUT_ATTR, i) for i in ins],
                        [_query(handle, _OUTPUT_ATTR, i) for i in outs], [_query(handle, _NATIVE_OUTPUT_ATTR, i) for i in outs])
    return handle.attrs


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


def _values(name: str, port: dict, attr: _Attr) -> list[int]:
    """The port's dimensions as the attribute states them, checked against the port's count."""
    dims = [int(d) for d in attr.dims[:attr.n_dims]]
    if not dims or len(dims) != attr.n_dims or attr.n_elems != int(np.prod(port["shape"])):
        raise ValueError(f"RKNN port {name!r} is {dims} of {attr.n_elems} values, the port {port['shape']}")
    return dims


def _packed(name: str, shape: list[int], native: _Attr):
    """How the NPU reads one input whose memory holds the native type and layout: the shape of that
    memory as an array of the native type, in what order the controller's NCHW values go into it, and
    what quantizes them. Any layout this cannot lay out exactly is refused (``_Unsupported``); the
    padding it keeps is the strides rknn_api.h names, ``w_stride`` and ``h_stride``."""
    if native.type not in _NATIVE:
        raise _Unsupported(f"is {_type_name(native.type)} as the NPU reads it, where the controller feeds "
                           "float32, float16 and quantized int8")
    dims = [int(d) for d in native.dims[:native.n_dims]]
    width, height = native.w_stride or 0, native.h_stride or 0
    if native.n_dims == 5 and native.fmt == _NC1HWC2 and len(shape) == 4:
        # (N, C1, H, W, C2): the channels in blocks of C2; the lanes past the model's stay zero.
        n, c1, h, w, c2 = dims
        if [shape[0], shape[2], shape[3]] != [n, h, w] or not 0 < shape[1] <= c1 * c2:
            raise _Unsupported(f"packed as {dims} for the port {shape}")
        memory, order = [n, c1, height or h, width or w, c2], "nc1hwc2"
    elif native.n_dims == 4 and native.fmt == _NHWC and shape == [dims[0], dims[3], dims[1], dims[2]]:
        memory, order = [dims[0], dims[1], width or dims[2], dims[3]], "nhwc"
    elif native.n_dims == 4 and native.fmt == _NCHW and dims == shape:
        memory, order = [*dims[:3], width or dims[3]], "nchw"
    elif native.n_dims != 4 and dims == shape:
        memory, order = dims, "as declared"
    else:
        raise _Unsupported(f"packed as {dims} in format {_FORMATS.get(native.fmt, native.fmt)} for the port {shape}")
    needed = int(np.prod(memory)) * np.dtype(_NATIVE[native.type]).itemsize
    if needed != native.size_with_stride:
        raise _Unsupported(f"laid out by the NPU as {memory} of {_type_name(native.type)}, {needed} bytes, "
                           f"where it says {native.size_with_stride}")
    quantize = None
    if native.type == _INT8:
        if native.qnt_type == _QNT_DFP:
            quantize = (float(2.0 ** native.fl), 0.0)
        elif native.qnt_type == _QNT_AFFINE and math.isfinite(native.scale) and native.scale != 0.0:
            quantize = (1.0 / native.scale, float(native.zp))
        else:
            raise _Unsupported("is int8 as the NPU reads it, without a scale to quantize by")
    return memory, order, quantize


def _written(name: str, port: dict, attr: _Attr, native: _Attr):
    """How the NPU writes one output: as float32 in the declared layout — what ``want_float`` gave —
    into memory the size of that or of the native tensor, whichever is larger (rknn_api.h: a modified
    type is allocated by its size). The array is shown as NCHW by a transpose when declared NHWC."""
    dims = _values(name, port, attr)
    return max(attr.n_elems * 4, attr.size_with_stride, native.size_with_stride), dims, attr.n_dims == 4 and attr.fmt == _NHWC


def _memory(mem, size: int, dtype) -> np.ndarray:
    """The NPU's buffer as an array. It is this binding's, and is not touched after close."""
    if not mem.contents.virt_addr or mem.contents.size < size:
        raise RuntimeError("RKNN create_mem returned no memory of the size asked for")
    raw = ctypes.cast(mem.contents.virt_addr, ctypes.POINTER(ctypes.c_uint8))
    return np.ctypeslib.as_array(raw, (size,)).view(dtype)


class _Calls:
    """One inference through librknnrt's ordinary calls, on buffers that live as long as this binding.

    RKNNLite.inference() describes and converts every tensor again on each call. For a small
    policy that costs more than the NPU run, on a core the controller also needs.

    Every ``RknnBackend.bind`` may make one of its own: a session is shared by resource id, and two
    nodes running the same model feed different constants into it, so no buffer is shared. The
    vendor calls take the buffers again each time (``rknn_inputs_set``); that costs at startup.
    """

    def __init__(self, handle: _Handle):
        self._handle = handle
        inputs, outputs, formats = handle.inputs, handle.outputs, ["nhwc" if n else "nchw" for n in handle.nhwc_inputs]

        def buffers(ports, nhwc):
            views, native = [], []
            for port, last in zip(ports, nhwc, strict=True):
                shape = port["shape"]
                last = last and len(shape) == 4
                buffer = np.zeros([shape[i] for i in (0, 2, 3, 1)] if last else shape, np.float32)
                native.append(buffer)
                views.append(buffer.transpose(0, 3, 1, 2) if last else buffer)
            return views, native

        # A separate object, so these signatures do not reach the vendor package's own calls.
        self._calls = []  # (the function, its name for the error)
        for name in ("inputs_set", "run", "outputs_get", "outputs_release"):
            self._calls.append((getattr(handle, name), name))
        views, self._sources = buffers(inputs, handle.nhwc_inputs)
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
        handle = self._handle
        if handle.runtime is None:
            raise RuntimeError("RKNN model is closed")
        handle.current = None  # the context runs on these buffers: a zero-copy sibling binds its own again
        for (call, name), arguments in zip(self._calls, self._arguments, strict=True):
            status = call(handle.context, *arguments)
            if status != 0:
                raise RuntimeError(f"RKNN {name} failed with code {status}")


class _ZeroCopy:
    """One inference on memory bound to the model once, through librknnrt's zero-copy calls.

    The memory of every port is made with ``rknn_create_mem`` and bound with ``rknn_set_io_mem``,
    once per binding, and a run writes the inputs into that memory and calls ``rknn_run``. An input
    is written as the NPU reads it wherever that layout is known — float16 for an fp16 model; NCHW,
    NHWC with the width stride, or NC1HWC2, the 5-D (N, C1, H, W, C2) blocks of channels the NPU
    makes of a 4-D input — and its memory is then the NPU's own (``pass_through``). Any other input
    is described to the runtime by the model's own attribute with float32 asked for, and the runtime
    converts it on each run, as ``rknn_inputs_set`` did. The outputs are read straight from their
    memory as float32 in the declared layout: the NPU converts them, as ``want_float`` did, and
    what is not finite stays so for the caller's checks. No cache is synced by hand: the context
    was made with no flag that leaves that to the caller (rknn_api.h, RKNN_FLAG_DISABLE_FLUSH_*_MEM_CACHE).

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
        self._pack = []  # (where the NPU reads, what goes there each run, quantization); no source: written in place
        self.converted = []  # the inputs the runtime converts on each run, and why
        self._attached = False
        self.inputs, self.outputs = {}, {}
        try:
            declared, natives, out_declared, out_native = _attributes(handle)
            for port, attr, native in zip(handle.inputs, declared, natives, strict=True):
                self._input(port, attr, native)
            for port, attr, native in zip(handle.outputs, out_declared, out_native, strict=True):
                self._output(port, attr, native)
            self._attach()
        except BaseException:
            if self._attached:  # bound in part: kept until the model closes, as a current binding is
                handle.parked.append(self)
            else:
                self.close()
            raise
        handle.bindings.add(self)

    def _alloc(self, attr, size: int):
        mem = self._handle.zero["create_mem"](self._handle.context, size)
        if not mem:
            raise RuntimeError("RKNN create_mem returned no memory")
        self._mems.append(mem)
        self._bound.append((mem, attr))
        return mem

    def _input(self, port, attr, native):
        name, shape = port["name"], port["shape"]
        try:
            memory, order, quantize = _packed(name, shape, native)
        except _Unsupported as exc:
            # The runtime's conversion, the C API reference's zero-copy flow: the memory holds what
            # the model declares, as float32, and rknn_run converts it.
            self.converted.append(f"input {name!r} ({exc})")
            dims = _values(name, port, attr)
            attr = _copy(attr)
            attr.type, attr.pass_through = _FLOAT32, 0
            size = max(attr.n_elems * 4, attr.size_with_stride)
            where = _memory(self._alloc(attr, size), size, np.float32).reshape(dims)
            self.inputs[name] = where.transpose(0, 3, 1, 2) if len(dims) == 4 and attr.fmt == _NHWC else where
            self._pack.append((None, None, None))
            return
        dtype = _NATIVE[native.type]
        native = _copy(native)
        native.pass_through = 1  # the memory holds the native type and layout: nothing is converted there
        where = _memory(self._alloc(native, native.size_with_stride), native.size_with_stride, dtype).reshape(memory)
        dims = [int(d) for d in native.dims[:native.n_dims]]
        if order == "nc1hwc2":
            where = where[:, :, :dims[2], :dims[3], :]
        elif order == "nhwc":
            where = where[:, :, :dims[2], :]
        elif order == "nchw":
            where = where[..., :dims[3]]
        if order == "nc1hwc2":
            n, c1, h, w, c2 = dims
            padded = np.zeros((n, c1 * c2, h, w), np.float32)
            buffer = padded[:, :shape[1]]  # the lanes past the model's channels stay zero
            source = padded.reshape(n, c1, c2, h, w).transpose(0, 1, 3, 4, 2)
        elif order == "nhwc":
            buffer = np.zeros(shape, np.float32)
            source = buffer.transpose(0, 2, 3, 1)
        elif quantize is None and dtype is np.float32 and list(memory) == dims:
            buffer, source = where, None  # read as the controller writes it: nothing per run
        else:
            buffer = np.zeros(shape, np.float32)
            source = buffer
        self.inputs[name] = buffer
        self._pack.append((where, source, quantize))

    def _output(self, port, attr, native):
        name = port["name"]
        size, physical, transposed = _written(name, port, attr, native)
        attr = _copy(attr)
        attr.type, attr.pass_through = _FLOAT32, 0
        where = _memory(self._alloc(attr, size), size, np.float32)
        where[:] = 0
        where = where[:attr.n_elems].reshape(physical)  # the rest is the native tensor's padding
        self.outputs[name] = where.transpose(0, 3, 1, 2) if transposed else where

    def _attach(self):
        """Bind this binding's memory to the context, the zero-copy way. After a failure no binding
        is assumed to be the context's: each binds its own again before it runs."""
        handle = self._handle
        handle.current = None
        for mem, attr in self._bound:
            status = handle.zero["set_io_mem"](handle.context, mem, ctypes.byref(attr))
            if status != 0:
                raise RuntimeError(f"RKNN set_io_mem failed with code {status}")
            self._attached = True  # the context holds this memory from here on
        handle.current = self._serial

    def run(self):
        """One inference over this binding's buffers: the inputs in, one vendor call, the outputs out."""
        handle = self._handle
        if handle.runtime is None:
            raise RuntimeError("RKNN model is closed")
        if self in handle.parked:
            raise RuntimeError("RKNN binding is closed")
        if handle.current != self._serial:
            self._attach()
        for where, source, quantize in self._pack:
            if source is None:
                continue
            if quantize is None:
                where[...] = source
            else:
                values = np.rint(source * quantize[0]) + quantize[1]
                where[...] = np.clip(values, -128, 127).astype(np.int8)
        status = handle.run(handle.context, None)
        if status != 0:
            raise RuntimeError(f"RKNN run failed with code {status}")

    def close(self):
        """The NPU's memory back, once. Closing the model does it for every binding still alive."""
        handle = self._handle
        if self._mems and handle.runtime is not None and not handle.closing and handle.current == self._serial:
            if self not in handle.parked:  # the context runs on this memory: it goes when the model does
                handle.parked.append(self)
            return
        mems, self._mems = self._mems, []
        if handle.current == self._serial:
            handle.current = None
        failed = 0
        while mems:
            status = handle.zero["destroy_mem"](handle.context, mems.pop())
            failed = failed or status
        if failed:
            raise RuntimeError(f"RKNN destroy_mem failed with code {failed}")

    def __del__(self):
        if self._mems:
            self.close()


def _reference(handle: _Handle) -> tuple:
    """The ordinary calls on one input, on the context before any memory is bound to it. Their
    failure is the model's own and propagates, as it did before there was zero-copy."""
    reference = _Calls(handle)
    rng = np.random.default_rng(0)
    values = {port["name"]: rng.normal(0, 0.3, port["shape"]).astype(np.float32) for port in handle.inputs}
    for name, value in values.items():
        reference.inputs[name][...] = value
    reference.run()
    return reference, values


def _agrees(handle: _Handle, bound: _ZeroCopy, reference: _Calls, values: dict) -> None:
    """The binding's run on the reference's input against its outputs, value for value (a
    quantized input may be rounded elsewhere by the ordinary calls, by up to half its step)."""
    for name, value in values.items():
        bound.inputs[name][...] = value
    try:
        bound.run()
    except Exception as exc:
        raise RuntimeError(f"its run failed ({exc})") from exc
    # A quantized input is rounded by up to half its step, where the ordinary calls may round elsewhere.
    close = {**_CLOSE, "atol": max([_CLOSE["atol"]] + [0.5 / quantize[0] for _, _, quantize in bound._pack if quantize])}
    for port in handle.outputs:
        name = port["name"]
        got, want = bound.outputs[name], reference.outputs[name]
        if not np.allclose(got, want, **close):
            raise RuntimeError(f"output {name!r} differs by up to {np.max(np.abs(got.astype(np.float64) - want)):.3g}")
    for value in bound.outputs.values():
        value[...] = 0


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

    def _load(self, model: Path):
        try:
            from rknnlite.api import RKNNLite
        except (ImportError, OSError) as exc:
            raise RuntimeError("RKNN requires rknn-toolkit-lite2 and librknnrt on this board") from exc

        runtime = RKNNLite(verbose=False)
        try:
            status = runtime.load_rknn(str(model))
            if status != 0:
                raise RuntimeError(f"RKNN load_rknn failed with code {status}")
            status = runtime.init_runtime(core_mask=self.core_mask)
            if status != 0:
                raise RuntimeError(f"RKNN init_runtime failed with code {status}")
            rt = getattr(runtime, "rknn_runtime", None)
            if not all(callable(getattr(rt, f, None)) for f in ("get_in_out_num", "get_tensor_attr")):
                raise RuntimeError("RKNN runtime does not expose tensor metadata")
            library, context = getattr(rt, "lib", None), getattr(rt, "context", None)
            library = getattr(library, "_name", None)
            if not isinstance(library, str) or type(context) is not int or not context:
                raise RuntimeError("RKNN runtime does not expose its library and context")
            n_in, n_out = rt.get_in_out_num()
            # A separate object, so these signatures do not reach the vendor package's own calls.
            handle = _Handle(runtime, ctypes.CDLL(library), context, Path(model).parent.name[:12])
            handle.inputs, handle.nhwc_inputs = _ports(rt, n_in, output=False)
            handle.outputs, handle.nhwc_outputs = _ports(rt, n_out, output=True)
            return handle, handle.inputs, handle.outputs
        except BaseException:
            runtime.release()
            raise

    def bind(self, handle: _Handle):
        """This caller's own resident buffers over the model's ports, and their run: on memory bound
        to the model once where the library and the model allow it, else on the ordinary calls."""
        if handle.runtime is None:
            raise RuntimeError("RKNN model is closed")
        if handle.refused is None and not all(handle.zero.get(call) for call in _ZERO_COPY):
            handle.refused = "this librknnrt has no zero-copy calls (rknn_create_mem, rknn_set_io_mem)"
        if handle.refused is not None:
            _note(handle, f"{handle.refused}: ordinary NPU calls")
            return _Calls(handle)
        reference, values = _reference(handle)  # on the context as it was, before any memory is bound
        try:
            bound = _ZeroCopy(handle)  # what it made is given back if this fails
        except Exception as exc:
            handle.refused = f"zero-copy memory cannot be bound ({exc})"
            _note(handle, f"{handle.refused}: ordinary NPU calls")
            return _Calls(handle)
        try:
            _agrees(handle, bound, reference, values)
        except Exception as exc:
            bound.close()  # the context runs on its memory: kept until the model closes
            handle.refused = f"the zero-copy self-check disagrees with the ordinary calls ({exc})"
            _note(handle, f"{handle.refused}: ordinary NPU calls")
            return _Calls(handle)
        if bound.converted:
            _note(handle, "zero-copy; the runtime converts " + ", ".join(bound.converted))
        return bound

    def close(self, handle: _Handle) -> None:
        if handle.runtime is not None:
            runtime, handle.runtime = handle.runtime, None
            handle.closing = True
            try:
                for bound in list(handle.bindings):
                    bound.close()
            finally:
                runtime.release()


def create_backend(**options) -> RknnBackend:
    return RknnBackend(**options)
