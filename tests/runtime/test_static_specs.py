"""Native plan descriptions must bind only built-in processor behavior."""

from functools import wraps

import numpy as np
import pytest

from botlab._runtime._processors import build_registry
from botlab._runtime._static_plan import describe
from botlab.sdk._runtime_types import Frame
from omo._kernel import native

REGISTRY = build_registry()


def _describe(kind, dims, **config):
    proc = REGISTRY[kind]()
    proc.init(config, dims)
    return proc, describe(kind, proc)


@pytest.mark.parametrize(("kind", "dims", "config", "opcode"), [
    ("proc-clock", [], {"unit": "steps"}, "clock"),
    ("proc-reorder", [4], {"indices": [2, 0, 2]}, "reorder"),
    ("proc-mux", [1, 2], {"channels": 2}, "mux"),
    ("proc-math", [1], {"operation": "add", "value": 2}, "scalar"),
    ("proc-math", [2], {"operation": "multiply", "value": 2}, "affine"),
    ("proc-vector-math", [2, 1], {"operation": "divide"}, "vector"),
    ("proc-clamp", [2], {"min": -18, "max": 18}, "clamp"),
    ("proc-action-hook", [2], {}, "copy"),
    ("out-mujoco", [2], {}, "copy"),
])
def test_builtin_descriptions(kind, dims, config, opcode):
    proc, spec = _describe(kind, dims, **config)
    cls, compute, array, guards, params = spec
    assert (cls, compute, array) == (type(proc), type(proc).compute, np.ndarray)
    assert isinstance(guards, tuple) and isinstance(params, tuple) and params[0] == opcode
    assert all(getattr(owner, name) is value or getattr(owner, name) == value
               for owner, name, value in guards)
    if kind == "proc-clock":
        assert params == ("clock", "index", Frame)
    elif kind == "proc-mux":
        assert params[1] is proc._offsets
    elif kind == "out-mujoco":
        assert params[1] == 2 and params[2] is proc._input_dims


def test_passive_observations_and_onnx_keep_distinct_dispatch():
    for kind, opcode in (("obs-actions", "observation"), ("model-onnx", "model")):
        assert describe(kind, REGISTRY[kind]())[4] == (opcode,)


def test_custom_handlers_and_nontrivial_merges_keep_python_behavior():
    proc, spec = _describe("proc-action-hook", [2])
    assert (proc, "run", None) in spec[3]
    proc.run = lambda x: -x
    assert describe("proc-action-hook", proc) is None
    proc.run = None
    proc._input = lambda inputs: inputs[1]
    assert describe("proc-action-hook", proc) is None
    assert _describe("out-mujoco", [1, 2])[1] is None
    assert _describe("out-mujoco", [2], nodeType="scene-robot", joint2motorIdx=[1, 0])[1] is None
    proc, _ = _describe("proc-clock", [], unit="seconds")
    assert describe("proc-math", proc) is None
    proc.compute = lambda *args: None
    assert describe("proc-clock", proc) is None


def test_class_level_instrumentation_before_compile_is_preserved(monkeypatch):
    cls = REGISTRY["proc-clock"]
    original = cls.compute

    @wraps(original)
    def wrapped(*args, **kwargs):
        return original(*args, **kwargs)

    monkeypatch.setattr(cls, "compute", wrapped)
    assert _describe("proc-clock", [], unit="seconds")[1] is None


def test_history_guards_config_but_not_rolling_state():
    proc, spec = _describe("proc-history", [2], stackSize=3, initialFillValue=1, sampleDecimation=2)
    assert spec[4] == ("history", np.ndarray, proc._ring, proc._initial_fill_value, 2, 3, 2)
    names = {name for _, name, _ in spec[3]}
    assert {"_fill_initial_history", "_ring", "_initial_fill_value", "_whole_ring"} <= names
    assert not names.intersection({"_cursor", "_step_count", "_has_sample"})
    assert _describe("proc-history", [2], stackSize=3, order="newest-first")[1] is None


def test_pd_guards_both_processor_and_controller_and_excludes_dynamic_gains():
    config = {"kps": [2], "kds": [.4], "effortLimit": [5]}
    proc, spec = _describe("proc-pd", [1, 1, 1], **config)
    c = proc._controller
    assert spec[4] == ("pd", np.ndarray, proc._target_dof_pos, 1, c._kps64, c._kds64,
                       c._effort_min64, c._effort_max64)
    assert (c, "compute", c.compute) in spec[3]
    assert (proc, "_position_target", proc._position_target) in spec[3]
    c.compute = lambda *args: None
    assert describe("proc-pd", proc) is None
    assert _describe("proc-pd", [1, 1, 1, 1], kpsInputSlot=3, **config)[1] is None
    assert _describe("proc-pd", [1, 1, 1], targetBlendSteps=2, **config)[1] is None


@pytest.mark.parametrize("width", [np.int64(2), True, 1 << 80])
def test_non_native_dimensions_do_not_break_plan_compilation(width):
    proc, _ = _describe("proc-reorder", [2], indices=[1, 0])
    proc._input_dim = width
    assert describe("proc-reorder", proc) is None


@pytest.mark.skipif(native is None, reason="optional native plan")
@pytest.mark.parametrize(("lo", "hi"), [(0, 1), (-1, 0), (0, 0.1)])
def test_mixed_clamp_defers_signed_zero_ties_and_nonfinite_input(lo, hi):
    proc, spec = _describe("proc-clamp", [4], min=lo, max=hi)
    assert spec[4] == ("clamp", proc._min_values, proc._max_values)
    obs = REGISTRY["obs-actions"]()
    source = np.array([-2., 2., .25, .125], np.float32)
    obs.set_data(source)
    step = ("clip", "proc-clamp", proc, ((obs, 0, 0),), [None])
    plan = native.Plan((step,), (spec,))
    out = proc.output_buffers[0]
    expected = np.empty_like(out)
    for last, direct in ((.125, 1), (-0., 0)):
        source[-1] = last
        source.clip(proc._min_values, proc._max_values, out=expected)
        plan.run(None, None)
        assert plan.stats["native"] == direct
        assert out.tobytes() == expected.tobytes()
    source[-1] = np.nan
    out.fill(10)
    with pytest.raises(ValueError, match=r"input\[3\] is not finite"):
        plan.run(None, None)
    np.testing.assert_array_equal(out, [10] * 4)


@pytest.mark.skipif(native is None, reason="optional native plan")
def test_live_bound_edits_and_mismatched_kernel():
    proc, spec = _describe("proc-clamp", [2], min=-1, max=1)
    obs = REGISTRY["obs-actions"]()
    source = np.array([0., .5], np.float32)
    obs.set_data(source)
    step = ("clip", "proc-clamp", proc, ((obs, 0, 0),), [None])
    plan = native.Plan((step,), (spec,))
    for _ in range(3):
        plan.run(Frame(.02, 0, 0), None)
    assert plan.stats["native"] == 1
    proc._min_values[:] = [2, np.nan]
    plan.run(Frame(.02, .02, 1), None)
    expected = source.clip(proc._min_values, proc._max_values)
    np.testing.assert_array_equal(proc.output_buffers[0], expected)
    assert plan.stats["fallback"] == 1
    with pytest.raises(TypeError, match="does not match"):
        native.Plan((step,), ((*spec[:4], ("observation",)),))
