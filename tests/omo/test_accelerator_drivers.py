"""Exercise the OMO hardware adapters with SDK-shaped doubles on a CPU host."""

import ctypes
import gc
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from botlab.compat import zip

from omo.acceleration import bpu, rknn

FLOAT32, FLOAT16, INT8, UINT8 = rknn._FLOAT32, rknn._FLOAT16, rknn._INT8, 3
NCHW, NHWC = rknn._NCHW, rknn._NHWC
SHAPE = [1, 2, 3, 4]


class Librknnrt:
    """librknnrt's zero-copy calls on a CPU host. ``rknn_query`` tells the ports as rknnlite's
    runtime object does (``get_in_out_num`` and ``get_tensor_attr``) and, for an input, the NPU's side
    of it: ``kind`` (float16 unless set), a 4-D tensor NHWC with ``pad`` elements of width stride past
    its width and ``slop`` bytes past that. The memory ``rknn_create_mem`` hands out is a ctypes
    buffer; ``rknn_run`` reads each bound input as its attribute says it lies, gives ``infer`` float32
    arrays in the controller's layout and writes each bound output as float32 in its declared layout.
    ``log`` has every call in order; ``fail`` names the call that fails."""

    def __init__(self, infer, runtime):
        self.infer, self.runtime, self.fail = infer, runtime, None
        self.log, self.kind, self.pad, self.slop, self.native_format = [], FLOAT16, 1, 0, None
        self.blocks = {}  # fd -> [rknn_tensor_mem, its buffer, alive]
        self.inputs, self.outputs = {}, {}  # index -> (memory, attribute as bound)
        for name in ("query", "create_mem", "set_io_mem", "run", "destroy_mem"):
            setattr(self, "rknn_" + name, self._entry(name))

    def _entry(self, name):
        def call(context, *args):
            assert context == 77
            if self.fail == name:  # a status call says -1; the one that makes memory says NULL
                return None if name == "create_mem" else -1
            return getattr(self, "_" + name)(*args) or 0
        return call

    @property
    def calls(self):
        return [entry[0] for entry in self.log]

    def _query(self, command, info, size):
        index = ctypes.cast(info, ctypes.POINTER(rknn._Attr)).contents.index
        self.log.append(("query", command, index))
        if command == rknn._IN_OUT_NUM:
            assert size == ctypes.sizeof(rknn._Counts)
            inputs, outputs = self.runtime.get_in_out_num()
            counts = ctypes.cast(info, ctypes.POINTER(rknn._Counts)).contents
            counts.n_input, counts.n_output = inputs, outputs
            return
        assert size == ctypes.sizeof(rknn._Attr)
        attr = ctypes.cast(info, ctypes.POINTER(rknn._Attr)).contents
        told = self.runtime.get_tensor_attr(index, is_output=command != rknn._NATIVE_INPUT_ATTR)
        name = told.name.encode() if isinstance(told.name, str) else told.name
        attr.n_dims, attr.name = told.n_dims, name
        dims = [int(d) for d in told.dims]
        for i, dim in enumerate(dims):
            attr.dims[i] = dim
        attr.n_elems = int(np.prod(dims))
        attr.size = attr.size_with_stride = attr.n_elems * 4
        attr.fmt, attr.type, attr.qnt_type, attr.scale, attr.zp, attr.fl = told.fmt, FLOAT32, 0, 1.0, 0, 0
        attr.w_stride, attr.pass_through, attr.h_stride = 0, 0, 0
        if command != rknn._NATIVE_INPUT_ATTR:
            return
        attr.type = self.kind
        itemsize = {FLOAT32: 4, FLOAT16: 2, INT8: 1, UINT8: 1}[self.kind]
        if self.kind == INT8:
            attr.qnt_type, attr.scale, attr.zp = rknn._QNT_AFFINE, 0.01, -3
        attr.size = attr.n_elems * itemsize
        if attr.n_dims == 4:
            attr.fmt = self.native_format or NHWC
            if told.fmt == NCHW:
                attr.dims[0], attr.dims[1], attr.dims[2], attr.dims[3] = dims[0], dims[2], dims[3], dims[1]
            if attr.fmt == NHWC:
                attr.w_stride = attr.dims[2] + self.pad
        attr.size_with_stride = int(np.prod(self._memory_shape(attr))) * itemsize + self.slop

    @staticmethod
    def _memory_shape(attr):
        dims = list(attr.dims[:attr.n_dims])
        if attr.n_dims == 4 and attr.fmt == NHWC:
            return [dims[0], dims[1], attr.w_stride or dims[2], dims[3]]
        return dims[:-1] + [attr.w_stride or dims[-1]]

    def _create_mem(self, size):
        self.log.append(("create_mem", size))
        buffer = ctypes.create_string_buffer(size)
        mem = rknn._Mem(ctypes.addressof(buffer), 0, len(self.blocks) + 1, 0, size, 0, None)
        self.blocks[mem.fd] = [mem, buffer, True]
        return ctypes.pointer(mem)

    def _alive(self, mem):
        block = self.blocks[mem.contents.fd]
        assert block[2], "memory read after rknn_destroy_mem"
        return block[0]

    def _set_io_mem(self, mem, attr):
        self._alive(mem)
        attr = rknn._Attr.from_buffer_copy(ctypes.cast(attr, ctypes.POINTER(rknn._Attr)).contents)
        self.log.append(("set_io_mem", mem.contents.fd, attr.index, attr.type, attr.fmt, attr.pass_through))
        (self.inputs if attr.pass_through else self.outputs)[attr.index] = (mem, attr)

    def _run(self, extend):
        assert extend is None
        self.log.append(("run",))
        results = self.infer([self._read(*self.inputs[i]) for i in sorted(self.inputs)])
        for index in sorted(self.outputs):
            self._write(*self.outputs[index], results[index])

    def _read(self, mem, attr):
        raw = (ctypes.c_char * attr.size_with_stride).from_address(self._alive(mem).virt_addr)
        array = np.frombuffer(raw, dtype=rknn._NATIVE[attr.type]).reshape(self._memory_shape(attr))
        if attr.n_dims == 4 and attr.fmt == NHWC:
            array = array[:, :, :attr.dims[2], :].transpose(0, 3, 1, 2)
        else:
            array = array[..., :attr.dims[attr.n_dims - 1]]
        if attr.type == INT8:  # what the NPU makes of it
            array = (array.astype(np.float32) - attr.zp) * attr.scale
        return np.ascontiguousarray(array, np.float32)

    def _write(self, mem, attr, values):
        dims = list(attr.dims[:attr.n_dims])
        if attr.n_dims == 4 and attr.fmt == NHWC:
            values = values.transpose(0, 2, 3, 1)
        assert list(values.shape) == dims, (values.shape, dims)
        data = np.ascontiguousarray(values, dtype="<f4").tobytes()
        ctypes.memmove(self._alive(mem).virt_addr, data, len(data))

    def _destroy_mem(self, mem):
        mem = self._alive(mem)
        self.log.append(("destroy_mem", mem.fd))
        self.blocks[mem.fd][2] = False
        ctypes.memset(mem.virt_addr, 0xEE, mem.size)


def attr(name, dims, fmt=0):
    return SimpleNamespace(name=name, n_dims=len(dims), dims=dims, fmt=fmt)


PORTS = [attr(b"image\0", [1, 3, 4, 2], 1), attr(b"state", SHAPE), attr(b"depth", [1, 58, 87])]
OUTPUTS = [attr(b"out", [1, 3, 4, 2], 1), attr(b"latent", [1, 32])]
QUERIES = [("query", 0, 0), ("query", 8, 0), ("query", 8, 1), ("query", 8, 2), ("query", 2, 0), ("query", 2, 1)]
#: The memory of the five ports, in order: image and state NHWC fp16 with their width padded to a
#: stride one past it, depth packed fp16, out and latent float32.
SIZES = [60, 60, 10092, 96, 128]
BOUND = [
    ("set_io_mem", 1, 0, FLOAT16, NHWC, 1), ("set_io_mem", 2, 1, FLOAT16, NHWC, 1),
    ("set_io_mem", 3, 2, FLOAT16, NCHW, 1), ("set_io_mem", 4, 0, FLOAT32, NHWC, 0),
    ("set_io_mem", 5, 1, FLOAT32, NCHW, 0),
]


@pytest.fixture
def lite(monkeypatch):
    model = Mock()
    model.load_rknn.return_value = model.init_runtime.return_value = 0
    rt = model.rknn_runtime
    rt.get_in_out_num.return_value = len(PORTS), len(OUTPUTS)
    rt.get_tensor_attr.side_effect = lambda i, is_output: (OUTPUTS if is_output else PORTS)[i]
    rt.context, rt.lib = 77, SimpleNamespace(_name="/vendor/librknnrt.so")
    model.inference.side_effect = lambda inputs: [inputs[0], inputs[2].reshape(1, -1)[:, :32]]
    model.native = Librknnrt(model.inference, rt)
    model.release.side_effect = lambda: model.native.log.append(("destroy",))
    real = ctypes.CDLL
    # Only the vendor library: other packages (llvmlite for one) load theirs through ctypes too.
    monkeypatch.setattr(ctypes, "CDLL", lambda path, *args, **kwargs: (
        model.native if path == "/vendor/librknnrt.so" else real(path, *args, **kwargs)))
    monkeypatch.setitem(sys.modules, "rknnlite.api", SimpleNamespace(RKNNLite=Mock(return_value=model)))
    return model


def feed(bound, image, state, depth):
    bound.inputs["image"][...] = image
    bound.inputs["state"][...] = state
    bound.inputs["depth"][...] = depth


def test_rknn_binds_its_memory_once_and_runs_on_it(lite, tmp_path):
    backend = rknn.create_backend(core_mask=3)
    assert backend.describe()["formats"] == [".rknn"]
    path = tmp_path / "policy.rknn"
    path.with_suffix(".rknn.ports.json").write_text("untrusted")
    handle, inputs, outputs = backend.load(path)
    lite.load_rknn.assert_called_once_with(str(path))
    lite.init_runtime.assert_called_once_with(core_mask=3)
    assert inputs == [{"name": n, "dtype": "float32", "shape": s} for n, s in (
        ("image", SHAPE), ("state", SHAPE), ("depth", [1, 58, 87]))]
    assert outputs == [{"name": n, "dtype": "float32", "shape": s} for n, s in (
        ("out", SHAPE), ("latent", [1, 32]))]
    native = lite.native
    assert native.log == QUERIES  # the counts, every input as the NPU reads it, every output as declared
    bound = backend.bind(handle)
    assert list(bound.inputs) == ["image", "state", "depth"] and list(bound.outputs) == ["out", "latent"]
    # The memory of every port, then bound once: nothing per run.
    assert native.log[6:] == [("create_mem", size) for size in SIZES] + BOUND
    image = np.arange(24, dtype=np.float32).reshape(SHAPE)
    # Values float16 holds exactly: what comes back out of the NPU's memory is what went in.
    state, depth = image[..., ::-1], np.arange(5046, dtype=np.float32).reshape(1, 58, 87) % 16 / 4
    feed(bound, image, state, depth)
    bound.run()
    assert native.log[len(QUERIES) + len(SIZES) + len(BOUND):] == [("run",)]
    given = lite.inference.call_args.args[0]
    # The controller's float32 NCHW, as the NPU read them back out of fp16 memory with its strides.
    for wanted, got in zip((image, state, depth), given, strict=True):
        np.testing.assert_array_equal(got, wanted)
    np.testing.assert_array_equal(bound.outputs["out"], image)
    np.testing.assert_array_equal(bound.outputs["latent"], depth.reshape(1, -1)[:, :32])
    assert bound.outputs["out"].flags.c_contiguous is False  # declared NHWC, shown as NCHW
    assert bound.outputs["latent"].flags.c_contiguous
    assert all(buffer.flags.c_contiguous for buffer in bound.inputs.values())
    feed(bound, image * 2, state, depth)
    bound.run()
    assert native.log[-1] == ("run",) and len(native.log) == len(QUERIES) + len(SIZES) + len(BOUND) + 2
    np.testing.assert_array_equal(bound.outputs["out"], image * 2)
    # Outputs are converted, not filtered: what is not finite reaches the caller's checks as it is.
    lite.inference.side_effect = lambda inputs: [np.full(SHAPE, np.nan, np.float32),
                                                  inputs[2].reshape(1, -1)[:, :32]]
    bound.run()
    assert np.isnan(bound.outputs["out"]).all()
    backend.close(handle)
    assert native.log[-6:] == [("destroy_mem", fd) for fd in range(5, 0, -1)] + [("destroy",)]
    backend.close(handle)
    lite.release.assert_called_once_with()
    with pytest.raises(RuntimeError, match="closed"):
        backend.bind(handle)
    # A binding that outlives its model must not reach the vendor library with a freed context.
    with pytest.raises(RuntimeError, match="RKNN model is closed"):
        bound.run()
    assert native.log[-1] == ("destroy",)


def test_rknn_bindings_keep_their_own_buffers(lite, tmp_path):
    """A session is shared by resource id: two nodes feeding one model different constants each
    bind memory of their own, the context runs on the memory bound last, and one's run leaves the
    other's inputs and outputs alone."""
    backend = rknn.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    native = lite.native
    first, second = backend.bind(handle), backend.bind(handle)

    def rebound(base):
        return [(name, fd + base, *rest) for name, fd, *rest in BOUND]

    assert native.log[len(QUERIES):] == [
        *[("create_mem", size) for size in SIZES], *BOUND,
        *[("create_mem", size) for size in SIZES], *rebound(5),
    ]
    data, depth = np.ones(SHAPE, np.float32), np.full((1, 58, 87), 1, np.float32)
    for _ in range(2):
        for bound, factor in ((first, 1), (second, 2)):
            feed(bound, data * factor, data * factor, depth * factor)
            bound.run()
    # Each run binds its own memory first: the other node's ran since.
    assert native.log[len(QUERIES) + 2 * len(SIZES) + 2 * len(BOUND):] == [
        *rebound(0), ("run",), *rebound(5), ("run",), *rebound(0), ("run",), *rebound(5), ("run",),
    ]
    np.testing.assert_array_equal(first.outputs["out"], data)
    np.testing.assert_array_equal(second.outputs["out"], data * 2)
    backend.close(handle)
    destroyed = [entry for entry in native.log[-11:] if entry != ("destroy",)]
    # Each binding's memory, newest first; the bindings in whatever order they are kept.
    assert destroyed in ([("destroy_mem", fd) for fd in range(5, 0, -1)] + [("destroy_mem", fd) for fd in range(10, 5, -1)],
                         [("destroy_mem", fd) for fd in range(10, 5, -1)] + [("destroy_mem", fd) for fd in range(5, 0, -1)])
    assert native.log[-1] == ("destroy",)


def test_rknn_a_dropped_binding_gives_its_memory_back_while_the_model_lives(lite, tmp_path):
    backend = rknn.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    native = lite.native
    bound = backend.bind(handle)
    del bound
    gc.collect()
    assert native.log[-5:] == [("destroy_mem", fd) for fd in range(5, 0, -1)]
    lite.release.assert_not_called()
    again = backend.bind(handle)
    again.inputs["image"][...] = 1
    again.run()
    assert native.log[-11:] == [("create_mem", size) for size in SIZES] + [
        (name, fd + 5, *rest) for name, fd, *rest in BOUND] + [("run",)]
    backend.close(handle)
    assert native.log[-6:] == [("destroy_mem", fd) for fd in range(10, 5, -1)] + [("destroy",)]


@pytest.mark.parametrize("step, created, error", [
    ("create_mem", 0, "RKNN create_mem returned no memory"),
    ("set_io_mem", 5, "RKNN set_io_mem failed with code -1"),
    ("run", 5, "RKNN run failed with code -1"),
])
def test_rknn_reports_the_vendor_call_that_failed_and_keeps_nothing_half_bound(lite, tmp_path, step, created, error):
    backend = rknn.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    native = lite.native
    native.log.clear()
    native.fail = step
    if step == "run":
        bound = backend.bind(handle)
        bound.inputs["image"][...] = 1
        with pytest.raises(RuntimeError, match=error):
            bound.run()
        assert native.log[len(SIZES) + len(BOUND):] == []  # no run reached, nothing given back
        native.fail = None
        bound.run()  # the binding is as it was: nothing to bind again
        assert native.log[-1] == ("run",) and len(native.log) == len(SIZES) + len(BOUND) + 1
    else:
        with pytest.raises(RuntimeError, match=error):
            backend.bind(handle)
        # What was made is given back, and no binding is taken for the context's after a failure.
        assert native.log[-created:] == [("destroy_mem", fd) for fd in range(created, 0, -1)]
        assert handle.current is None
    backend.close(handle)
    lite.release.assert_called_once_with()


def test_rknn_after_a_failed_bind_the_sibling_binds_its_memory_again(lite, tmp_path):
    backend = rknn.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    native = lite.native
    healthy = backend.bind(handle)
    healthy.run()
    native.fail = "set_io_mem"
    with pytest.raises(RuntimeError, match="RKNN set_io_mem failed"):
        backend.bind(handle)
    native.fail = None
    healthy.inputs["image"][...] = 1
    healthy.run()
    assert native.log[-6:-1] == BOUND and native.log[-1] == ("run",)
    backend.close(handle)


def test_rknn_feeds_int8_inputs_by_their_scale_and_refuses_what_it_cannot_feed(lite, tmp_path):
    backend = rknn.create_backend()
    native = lite.native
    native.kind = UINT8
    with pytest.raises(ValueError, match="RKNN input 'image' is uint8"):
        backend.load(tmp_path / "policy.rknn")
    native.kind = FLOAT16
    native.slop = 8
    with pytest.raises(ValueError, match=r"RKNN input 'image' is laid out by the NPU as \(1, 3, 5, 2\)"):
        backend.load(tmp_path / "policy.rknn")
    native.slop, native.native_format = 0, 2
    with pytest.raises(ValueError, match="Unsupported RKNN tensor layout"):
        backend.load(tmp_path / "policy.rknn")
    native.log.clear()
    native.native_format, native.kind = None, INT8
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    bound = backend.bind(handle)
    native.log = native.log[len(QUERIES):]
    assert native.log == [("create_mem", size) for size in (30, 30, 5046, 96, 128)] + [
        *((name, fd, index, INT8, fmt, passed) for name, fd, index, _, fmt, passed in BOUND[:3]),
        *BOUND[3:]]
    image = np.linspace(-1.0, 1.0, 24, dtype=np.float32).reshape(SHAPE)
    depth = np.linspace(-1.0, 1.0, 5046, dtype=np.float32).reshape(1, 58, 87)
    feed(bound, image, image, depth)
    bound.run()
    for wanted, got in zip((image, image, depth), lite.inference.call_args.args[0], strict=True):
        np.testing.assert_allclose(got, wanted, atol=0.01 / 2 + 1e-6)
    backend.close(handle)
    assert lite.release.call_count == 4  # each refused model, and this one


def test_rknn_pins_the_vendor_header_layout():
    """rknn_api.h of librknnrt 2.5.0 (airockchip/rknn-toolkit2 v2.5.0), as rknn.py quotes it."""
    assert ctypes.sizeof(rknn._Attr) == 376
    assert [(name, getattr(rknn._Attr, name).offset) for name, _ in rknn._ATTR_FIELDS] == [
        ("index", 0), ("n_dims", 4), ("dims", 8), ("name", 72), ("n_elems", 328), ("size", 332),
        ("fmt", 336), ("type", 340), ("qnt_type", 344), ("fl", 348), ("zp", 352), ("scale", 356),
        ("w_stride", 360), ("size_with_stride", 364), ("pass_through", 368), ("h_stride", 372),
    ]
    assert ctypes.sizeof(rknn._Mem) == 40
    assert [(name, getattr(rknn._Mem, name).offset) for name, _ in rknn._MEM_FIELDS] == [
        ("virt_addr", 0), ("phys_addr", 8), ("fd", 16), ("offset", 20), ("size", 24), ("flags", 28),
        ("priv_data", 32),
    ]
    assert ctypes.sizeof(rknn._Counts) == 8


def test_rknn_prefers_the_installed_runtime_only_while_loading(lite, tmp_path, monkeypatch):
    from omo.acceleration import auto

    opened = []

    class Library:
        def __init__(self, name, *args, **kwargs):
            opened.append(name)
            for call in ("query", "create_mem", "set_io_mem", "run", "destroy_mem"):
                setattr(self, "rknn_" + call, getattr(lite.native, "rknn_" + call))

    lite.rknn_runtime.lib._name = "vendor"
    monkeypatch.setattr(ctypes, "CDLL", Library)
    monkeypatch.setattr(auto, "npu_home", lambda: tmp_path)
    library = tmp_path / "lib" / "librknnrt.so"
    lite.load_rknn.side_effect = lambda path: ctypes.CDLL("/usr/lib/librknnrt.so") and 0
    rknn.create_backend().load(tmp_path / "policy.rknn")
    library.parent.mkdir()
    library.touch()
    rknn.create_backend().load(tmp_path / "policy.rknn")
    assert opened == ["/usr/lib/librknnrt.so", "vendor", str(library), "vendor"] and ctypes.CDLL is Library


@pytest.mark.parametrize("failure", [
    "load", "init", "missing", "context", "duplicate", "dynamic", "layout", "calls",
])
def test_rknn_releases_on_load_failure(lite, tmp_path, failure):
    if failure == "load":
        lite.load_rknn.return_value = -1
    elif failure == "init":
        lite.init_runtime.return_value = -2
    elif failure == "missing":
        lite.rknn_runtime = None
    elif failure == "context":
        lite.rknn_runtime.context = 0
    elif failure == "calls":
        del lite.native.rknn_set_io_mem
    else:
        bad = {
            "duplicate": attr("same", [1, 2]),
            "dynamic": attr("x", [1, -1]),
            "layout": attr("x", [1, 3, 4, 2], 2),
        }
        lite.rknn_runtime.get_tensor_attr.side_effect = lambda *a, **kw: bad[failure]
    with pytest.raises((ValueError, RuntimeError), match="RKNN"):
        rknn.create_backend().load(tmp_path / "policy.rknn")
    lite.release.assert_called_once_with()


def test_rknn_bound_inputs_carry_the_port_shapes(lite, tmp_path):
    backend = rknn.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    bound = backend.bind(handle)
    assert bound.inputs["image"].shape == bound.inputs["state"].shape == tuple(SHAPE)
    data = np.ones(SHAPE, dtype=np.float32)
    # A bound input keeps its port's shape: a write that does not fit is refused before the
    # vendor library.
    with pytest.raises(ValueError):
        bound.inputs["image"][...] = data.reshape(1, 3, 4, 2)
    with pytest.raises(ValueError):
        bound.inputs["image"][...] = data[..., ::2]
    np.testing.assert_array_equal(bound.inputs["image"], np.zeros(SHAPE, np.float32))
    assert "run" not in lite.native.calls
    backend.close(handle)


@pytest.fixture
def hbm(monkeypatch):
    runtime = SimpleNamespace(
        model_names=["policy"],
        input_names={"policy": ["obs"]},
        output_names={"policy": ["actions", "hidden"]},
        input_shapes={"policy": {"obs": [1, 4]}},
        output_shapes={"policy": {"actions": [1, 2], "hidden": [1, 4]}},
        input_dtypes={"policy": {"obs": SimpleNamespace(name="F32")}},
        run=Mock(),
        set_scheduling_params=Mock(),
        release=Mock(),
    )
    factory = Mock(return_value=runtime)
    monkeypatch.setitem(sys.modules, "hbm_runtime", SimpleNamespace(HB_HBMRuntime=factory))
    return runtime


@pytest.mark.parametrize("fmt", [".bin", ".hbm"])
def test_bpu_named_ports_and_per_model_scheduling(hbm, tmp_path, fmt):
    backend = bpu.create_backend(bpu_cores=[0], priority=5)
    assert fmt in backend.describe()["formats"]
    handle, inputs, outputs = backend.load(tmp_path / ("policy" + fmt))
    assert inputs == [{"name": "obs", "shape": [1, 4], "dtype": "float32"}]
    assert [p["name"] for p in outputs] == ["actions", "hidden"]
    hbm.set_scheduling_params.assert_called_once_with(priority={"policy": 5}, bpu_cores={"policy": [0]})
    values = np.array([[1.0, -2.0, 0.5, 0.0]], dtype=np.float32)
    raw = {"hidden": values, "actions": values[:, :2] * 2}
    hbm.run.return_value = {"policy": raw} if fmt == ".hbm" else raw
    bound = backend.bind(handle)
    assert list(bound.inputs) == ["obs"] and list(bound.outputs) == ["actions", "hidden"]
    bound.inputs["obs"][...] = values
    bound.run()
    np.testing.assert_array_equal(hbm.run.call_args.args[0]["policy"]["obs"], values)
    np.testing.assert_array_equal(bound.outputs["actions"], [[2, -4]])
    np.testing.assert_array_equal(bound.outputs["hidden"], values)
    backend.close(handle)
    backend.close(handle)
    hbm.release.assert_called_once_with()
    with pytest.raises(RuntimeError, match="closed"):
        backend.bind(handle)
    with pytest.raises(RuntimeError, match="BPU model is closed"):
        bound.run()
    assert hbm.run.call_count == 1


def test_bpu_bindings_keep_their_own_buffers(hbm, tmp_path):
    backend = bpu.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.bin")
    first, second = backend.bind(handle), backend.bind(handle)
    hbm.run.side_effect = lambda feeds: {"policy": {
        "actions": feeds["policy"]["obs"][:, :2], "hidden": feeds["policy"]["obs"]}}
    assert first.inputs["obs"] is not second.inputs["obs"]
    assert first.outputs["actions"] is not second.outputs["actions"]
    for _ in range(3):
        for bound, factor in ((first, 1.0), (second, 3.0)):
            bound.inputs["obs"][...] = np.full((1, 4), factor, np.float32)
            bound.run()
            np.testing.assert_array_equal(bound.outputs["actions"], [[factor, factor]])
            np.testing.assert_array_equal(bound.outputs["hidden"], np.full((1, 4), factor))


@pytest.mark.parametrize("failure", ["multiple", "dtype", "dynamic", "scheduling"])
def test_bpu_invalid_runtime_releases_on_load_failure(hbm, tmp_path, failure):
    if failure == "multiple":
        hbm.model_names.append("other")
    elif failure == "dtype":
        hbm.input_dtypes["policy"]["obs"].name = "U8"
    elif failure == "dynamic":
        hbm.input_shapes["policy"]["obs"] = [0, 4]
    else:
        del hbm.set_scheduling_params
    with pytest.raises((ValueError, RuntimeError), match="BPU"):
        bpu.create_backend(priority=1).load(tmp_path / "policy.bin")
    hbm.release.assert_called_once_with()


def test_bpu_checks_actual_tensor_names_shapes_and_types(hbm, tmp_path):
    backend = bpu.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.hbm")
    data = np.ones((1, 4), dtype=np.float32)
    bound = backend.bind(handle)
    assert bound.inputs["obs"].shape == (1, 4)
    # The bound input keeps its port's shape: a (4, 1) write is refused before the runtime.
    with pytest.raises(ValueError):
        bound.inputs["obs"][...] = data.T
    hbm.run.assert_not_called()
    for invalid in ({"other": data}, {"actions": data.T[:2]}, {"actions": data[:, :2].astype(np.int8)}):
        hbm.run.return_value = {"hidden": data, **invalid}
        with pytest.raises(RuntimeError, match="BPU"):
            bound.run()
    backend.close(handle)


@pytest.mark.parametrize("module, setting", [
    (bpu, {"priority": 256}), (bpu, {"bpu_cores": [False]}),
    (rknn, {"core_mask": 8}), (rknn, {"data_format": "other"}),
])
def test_driver_validates_options_without_vendor_imports(module, setting):
    with pytest.raises(ValueError):
        module.create_backend(**setting)


@pytest.mark.parametrize("module, package", [(bpu, "hbm_runtime"), (rknn, "rknnlite.api")])
def test_vendor_package_required_only_at_model_load(monkeypatch, module, package, tmp_path):
    monkeypatch.setitem(sys.modules, package, None)
    backend = module.create_backend()
    assert backend.describe()["provider"]
    with pytest.raises(RuntimeError, match="requires"):
        backend.load(tmp_path / "policy")
