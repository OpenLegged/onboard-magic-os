"""Exercise the OMO hardware adapters with SDK-shaped doubles on a CPU host."""

import ctypes
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from omo.acceleration import bpu, rknn


class Librknnrt:
    """The four vendor calls. ``infer`` maps flat input arrays to outputs, in port order."""

    def __init__(self, infer):
        self.infer, self.fail, self.formats, self.released = infer, None, [], 0
        for name in ("inputs_set", "run", "outputs_get", "outputs_release"):
            setattr(self, "rknn_" + name, self._entry(name))

    def _entry(self, name):
        def call(context, *args):
            assert context == 77
            return -1 if self.fail == name else getattr(self, "_" + name)(*args) or 0
        return call

    @staticmethod
    def _array(item):
        return np.ctypeslib.as_array(
            ctypes.cast(item.buf, ctypes.POINTER(ctypes.c_float)), (item.size // 4,))

    def _inputs_set(self, count, items):
        assert [items[i].index for i in range(count)] == list(range(count))
        assert all(items[i].type == items[i].pass_through == 0 for i in range(count))
        self.formats.append([items[i].fmt for i in range(count)])
        self.arrays = [self._array(items[i]).copy() for i in range(count)]

    def _run(self, _extend):
        self.results = self.infer(self.arrays)

    def _outputs_get(self, count, items, _extend):
        for i, value in enumerate(self.results):
            assert items[i].index == i and items[i].want_float and items[i].is_prealloc
            self._array(items[i])[:] = value

    def _outputs_release(self, _count, _items):
        self.released += 1


def attr(name, dims, fmt=0):
    return SimpleNamespace(name=name, n_dims=len(dims), dims=dims, fmt=fmt)


@pytest.fixture
def lite(monkeypatch):
    model = Mock()
    model.load_rknn.return_value = model.init_runtime.return_value = 0
    rt = model.rknn_runtime
    rt.get_in_out_num.return_value = 2, 1
    ports = [
        attr(b"image\0", [1, 3, 4, 2], 1),
        attr(b"state", [1, 2, 3, 4]),
    ]
    rt.get_tensor_attr.side_effect = lambda i, is_output: (
        attr(b"out", [1, 3, 4, 2], 1) if is_output else ports[i]
    )
    rt.context, rt.lib = 77, SimpleNamespace(_name="/vendor/librknnrt.so")
    model.inference.side_effect = lambda inputs: inputs[:1]
    model.native = Librknnrt(model.inference)
    real = ctypes.CDLL
    # Only the vendor library: other packages (llvmlite for one) load theirs through ctypes too.
    monkeypatch.setattr(ctypes, "CDLL", lambda path, *args, **kwargs: (
        model.native if path == "/vendor/librknnrt.so" else real(path, *args, **kwargs)))
    monkeypatch.setitem(sys.modules, "rknnlite.api", SimpleNamespace(RKNNLite=Mock(return_value=model)))
    return model


def test_rknn_runtime_order_mixed_layouts_and_roundtrip(lite, tmp_path):
    backend = rknn.create_backend(core_mask=3)
    assert backend.describe()["formats"] == [".rknn"]
    path = tmp_path / "policy.rknn"
    path.with_suffix(".rknn.ports.json").write_text("untrusted")
    handle, inputs, outputs = backend.load(path)
    lite.load_rknn.assert_called_once_with(str(path))
    lite.init_runtime.assert_called_once_with(core_mask=3)
    shape = [1, 2, 3, 4]
    assert inputs == [{"name": n, "dtype": "float32", "shape": shape} for n in ("image", "state")]
    assert outputs == [{"name": "out", "dtype": "float32", "shape": shape}]
    image = np.arange(24, dtype=np.float32).reshape(shape)
    state = image[..., ::-1]
    result = backend.infer(handle, {"state": state, "image": image})
    first, second = lite.native.arrays
    assert lite.native.formats == [[1, 0]] and lite.native.released == 1  # NHWC, NCHW
    np.testing.assert_array_equal(first, image.transpose(0, 2, 3, 1).ravel())
    np.testing.assert_array_equal(second, state.ravel())
    np.testing.assert_array_equal(result["out"], image)
    assert result["out"].flags.c_contiguous and result["out"].dtype == np.float32
    backend.close(handle)
    backend.close(handle)
    lite.release.assert_called_once_with()
    with pytest.raises(RuntimeError, match="closed"):
        backend.infer(handle, {})


def test_rknn_results_survive_the_next_inference(lite, tmp_path):
    backend = rknn.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    data = np.ones([1, 2, 3, 4], np.float32)
    first, second = (backend.infer(handle, {"state": data, "image": data * k})["out"] for k in (1, 2))
    np.testing.assert_array_equal(first, data)
    np.testing.assert_array_equal(second, data * 2)


@pytest.mark.parametrize("step", ["inputs_set", "run", "outputs_get", "outputs_release"])
def test_rknn_reports_the_vendor_call_that_failed(lite, tmp_path, step):
    backend = rknn.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    lite.native.fail = step
    data = np.ones([1, 2, 3, 4], np.float32)
    with pytest.raises(RuntimeError, match=f"RKNN {step} failed with code -1"):
        backend.infer(handle, {"state": data, "image": data})


def test_rknn_prefers_the_installed_runtime_only_while_loading(lite, tmp_path, monkeypatch):
    from omo.acceleration import auto

    opened = []

    class Library:
        def __init__(self, name, *args, **kwargs):
            opened.append(name)
            for call in ("inputs_set", "run", "outputs_get", "outputs_release"):
                setattr(self, "rknn_" + call, Mock())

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


@pytest.mark.parametrize("failure", ["load", "init", "missing", "context", "duplicate", "dynamic", "layout"])
def test_rknn_releases_on_load_failure(lite, tmp_path, failure):
    if failure == "load":
        lite.load_rknn.return_value = -1
    elif failure == "init":
        lite.init_runtime.return_value = -2
    elif failure == "missing":
        lite.rknn_runtime = None
    elif failure == "context":
        lite.rknn_runtime.context = 0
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


def test_rknn_rejects_wrong_layout(lite, tmp_path):
    backend = rknn.create_backend()
    handle, _, _ = backend.load(tmp_path / "policy.rknn")
    data = np.ones((1, 2, 3, 4), dtype=np.float32)
    with pytest.raises(ValueError, match="input shape"):
        backend.infer(handle, {"image": data.reshape(1, 3, 4, 2)})
    with pytest.raises(ValueError, match="input shape"):
        backend.infer(handle, {"image": data[:, :1], "state": data})
    lite.inference.assert_not_called()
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
    result = backend.infer(handle, {"obs": values})
    np.testing.assert_array_equal(hbm.run.call_args.args[0]["policy"]["obs"], values)
    np.testing.assert_array_equal(result["actions"], [[2, -4]])
    np.testing.assert_array_equal(result["hidden"], values)
    backend.close(handle)
    backend.close(handle)
    hbm.release.assert_called_once_with()
    with pytest.raises(RuntimeError, match="closed"):
        backend.infer(handle, {})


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
    with pytest.raises(ValueError, match="input shape"):
        backend.infer(handle, {"obs": data.T})
    hbm.run.assert_not_called()
    for invalid in ({"other": data}, {"actions": data.T[:2]}, {"actions": data[:, :2].astype(np.int8)}):
        hbm.run.return_value = {"hidden": data, **invalid}
        with pytest.raises(RuntimeError, match="BPU"):
            backend.infer(handle, {"obs": data})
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
