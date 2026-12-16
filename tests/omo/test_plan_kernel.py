"""OMO's plan kernel on botlab-python's plan description.

The description (:mod:`botlab.plan_description`) is the contract: what
a step computes, as data. The kernel's side of it is
``omo._plan_kernel._operation`` — the record the C++ ``Plan`` takes — and
``NativeKernel.compile``. botlab-python's own tests lock what each built-in
processor is described as; these lock that the kernel reads exactly that and
nothing private, that what the description does not cover stays on Python,
and what the extension then refuses.
"""

from dataclasses import replace
from functools import wraps

import numpy as np
import pytest
from botlab import Frame

# These have no public replacement: tests inspect built-in processors and
# their description builder directly.
from botlab._runtime._plan_description import describe_step
from botlab._runtime._processors import build_registry
from botlab.plan_description import (
    PLAN_DESCRIPTION_VERSION,
    AffineOp,
    ClampOp,
    ClockOp,
    HistoryOp,
    MotionSampleOp,
    MuxOp,
    PassthroughOp,
    PositionPdOp,
    ReorderOp,
    ScalarOp,
    VectorMathOp,
)
from botlab.plan_kernel import PlanExecutor, PlanKernelUnsupported, register_plan_kernel

from omo import _kernel
from omo._plan_kernel import NativeKernel, _operation

REGISTRY = build_registry()

#: Two frames of a three-dof, one-body motion, as a motion resource carries it.
_MOTION = {
    "frame_count": 3, "body_count": 1, "dof_count": 3, "fps": 2.0,
    "joint_position": np.arange(9), "joint_velocity": np.zeros(9),
    "body_position": np.zeros(9), "body_quaternion": [1.0, 0.0, 0.0, 0.0] * 3,
    "body_linear_velocity": np.zeros(9), "body_angular_velocity": np.zeros(9),
}




def _describe(kind, dims, **config):
    proc = REGISTRY[kind]()
    proc.init(config, dims)
    return proc, describe_step(0, "node", kind, proc, (), 0)


@pytest.mark.parametrize(("kind", "dims", "config", "opcode", "operation"), [
    ("proc-clock", [], {"unit": "steps"}, "clock", ClockOp),
    ("proc-clock", [], {"unit": "seconds"}, "clock", ClockOp),
    ("proc-reorder", [4], {"indices": [2, 0, 2]}, "reorder", ReorderOp),
    ("proc-mux", [1, 2], {"channels": 2}, "mux", MuxOp),
    ("proc-math", [1], {"operation": "add", "value": 2}, "scalar", ScalarOp),
    ("proc-math", [2], {"operation": "multiply", "value": 2}, "affine", AffineOp),
    ("proc-vector-math", [2, 1], {"operation": "divide"}, "vector", VectorMathOp),
    ("proc-clamp", [2], {"min": -18, "max": 18}, "clamp", ClampOp),
    ("proc-action-hook", [2], {}, "copy", PassthroughOp),
    ("out-mujoco", [2], {}, "copy", PassthroughOp),
    ("proc-history", [2], {"stackSize": 3}, "history", HistoryOp),
    ("proc-pd", [1, 1, 1], {"kps": [2], "kds": [.4], "effortLimit": [5]}, "pd", PositionPdOp),
    ("proc-motion-sample", [1], {"motionPath": "m", "motionData": _MOTION, "channel": "joint_position",
                                 "indices": [1], "interpolation": "nearest"}, "motion", MotionSampleOp),
])
def test_every_described_operation_becomes_the_extensions_record(kind, dims, config, opcode, operation):
    proc, step = _describe(kind, dims, **config)
    assert isinstance(step.operation, operation)
    spec = _operation(step)
    cls, compute, array, guards, params = spec
    # The class and the compute the description was made for, the array type
    # the operations read, and the live preconditions as the extension checks them.
    assert (cls, compute, array) == (type(proc), type(proc).compute, np.ndarray)
    assert params[0] == opcode and isinstance(params, tuple)
    assert isinstance(guards, tuple) and all(len(guard) == 3 for guard in guards)
    assert guards == tuple((g.owner, g.attribute, g.expected) for g in step.guards)
    if kind == "proc-clock":
        assert params == ("clock", "index" if config["unit"] == "steps" else "time", Frame)
    elif kind == "proc-mux":
        assert params == ("mux", list(step.operation.offsets)) and type(params[1]) is list
    elif kind == "out-mujoco":
        assert params == ("copy", 2, [2])
    elif kind == "proc-action-hook":
        assert params == ("copy", 2)
    elif kind == "proc-history":
        assert params == ("history", np.ndarray, step.operation.ring, None, 2, 3, 1)
    elif kind == "proc-pd":
        assert params == ("pd", np.ndarray, step.operation.target_dof_pos, 1,
                          step.operation.kps, step.operation.kds,
                          step.operation.effort_min, step.operation.effort_max)


def test_passive_observations_and_onnx_keep_distinct_dispatch():
    """A holder node is filled by the snapshot producer and an ONNX node runs its
    own session: both are described, for the kernel to count and leave alone."""
    for kind, opcode in (("obs-actions", "observation"), ("obs-constant", "observation"),
                         ("model-onnx", "model")):
        step = describe_step(0, "n", kind, REGISTRY[kind](), (), 0)
        assert type(step.operation).__name__ == {"observation": "ObservationOp", "model": "ModelOp"}[opcode]
        assert _operation(step) == (type(step.processor), step.compute, np.ndarray, (), (opcode,))


def test_what_the_description_does_not_cover_stays_on_python():
    """The kernel decides nothing itself: a step the description leaves without
    an operation (and says why) gets no record and keeps its own ``compute``."""
    proc, step = _describe("proc-action-hook", [2])
    assert step.operation is not None and step.unsupported is None
    proc.run = lambda x: -x
    step = describe_step(0, "node", "proc-action-hook", proc, (), 0)
    assert step.operation is None and step.unsupported
    assert _operation(step) is None
    assert _describe("out-mujoco", [1, 2])[1].operation is None
    assert _describe("out-mujoco", [2], nodeType="scene-robot", joint2motorIdx=[1, 0])[1].operation is None
    assert _describe("proc-history", [2], stackSize=3, order="newest-first")[1].operation is None
    assert _describe("proc-pd", [1, 1, 1, 1], kpsInputSlot=3, kps=[1], kds=[.1],
                     effortLimit=[1])[1].operation is None
    assert _describe("proc-pd", [1, 1, 1], targetBlendSteps=2, kps=[1], kds=[.1],
                     effortLimit=[1])[1].operation is None
    proc = _describe("proc-clock", [], unit="seconds")[0]
    assert describe_step(0, "n", "proc-math", proc, (), 0).operation is None
    proc.compute = lambda *args: None
    assert describe_step(0, "n", "proc-clock", proc, (), 0).operation is None


def test_class_level_instrumentation_before_compile_is_preserved(monkeypatch):
    cls = REGISTRY["proc-clock"]
    original = cls.compute

    @wraps(original)
    def wrapped(*args, **kwargs):
        return original(*args, **kwargs)

    monkeypatch.setattr(cls, "compute", wrapped)
    proc, step = _describe("proc-clock", [], unit="seconds")
    assert step.operation is None and _operation(step) is None


def test_guards_cover_configuration_not_rolling_state():
    _proc, history = _describe("proc-history", [2], stackSize=3, initialFillValue=1, sampleDecimation=2)
    names = {guard.attribute for guard in history.guards}
    assert {"_fill_initial_history", "_ring", "_initial_fill_value", "_whole_ring"} <= names
    assert not names.intersection({"_cursor", "_step_count", "_has_sample"})
    _proc, pd = _describe("proc-pd", [1, 1, 1], kps=[2], kds=[.4], effortLimit=[5])
    owners = {guard.owner for guard in pd.guards}
    assert owners == {pd.processor, pd.processor._controller}
    assert {"compute", "_dof_count", "_kps64"} <= {g.attribute for g in pd.guards if g.owner is not pd.processor}
    assert {"_position_target", "_compute_position", "_gain_input"} <= {
        g.attribute for g in pd.guards if g.owner is pd.processor}


@pytest.mark.parametrize("width", [np.int64(2), True, 1 << 80])
def test_non_native_dimensions_do_not_break_plan_compilation(width):
    proc, _step = _describe("proc-reorder", [2], indices=[1, 0])
    proc._input_dim = width
    assert describe_step(0, "n", "proc-reorder", proc, (), 0).operation is None


def test_an_operation_the_kernel_does_not_know_is_refused_by_name():
    _proc, step = _describe("proc-clamp", [2], min=-1, max=1)

    class Future:
        pass

    with pytest.raises(PlanKernelUnsupported, match="does not know: Future"):
        _operation(replace(step, operation=Future()))


def test_the_kernel_refuses_a_description_of_another_version():
    class Version:
        version = PLAN_DESCRIPTION_VERSION + 1

        def __getattr__(self, name):
            raise AssertionError("a version it does not know is refused before anything is read")

    with pytest.raises(PlanKernelUnsupported, match="was written for"):
        NativeKernel(None).compile(Version())


@pytest.mark.skipif(_kernel.native is None, reason="optional native plan")
def test_the_kernel_runs_a_described_plan_and_finds_its_runner_again():
    kernel = _kernel.install()
    previous = register_plan_kernel(kernel)
    try:
        plan = PlanExecutor({**REGISTRY})
        plan.compile([{"id": "c", "type": "obs-constant", "data": {"values": [1, 2, 4], "dim": 3}},
                      {"id": "x", "type": "proc-math", "data": {"operation": "multiply", "value": 2}},
                      {"id": "out", "type": "out-mujoco", "data": {}}],
                     [{"id": "e", "source": "c", "target": "x"},
                      {"id": "f", "source": "x", "target": "out"}])
        assert plan.kernel.accelerated and plan.kernel.kernel == "omo-native"
        runner = kernel.runner(plan.kernel.description)
        assert runner is plan._kernel_plan
        plan.get_processor("c").set_data(np.array([1, 2, 4], dtype=np.float32))
        plan.step()
        assert runner.stats == {"steps": 3, "native": 3, "model": 0, "fallback": 0}
        np.testing.assert_array_equal(plan.get_processor("x").output_buffers[0], [2, 4, 8])
        # Disposed: the runner is gone, and with it the description it kept.
        description = plan.kernel.description
        plan.dispose()
        assert kernel.runner(description) is None
        binding = plan.kernel
        assert (binding.accelerated, binding.reason, binding.description, binding.kernel) == (
            False, "plan disposed", None, None)
    finally:
        register_plan_kernel(previous)


@pytest.mark.skipif(_kernel.native is None, reason="optional native plan")
@pytest.mark.parametrize(("lo", "hi"), [(0, 1), (-1, 0), (0, 0.1)])
def test_mixed_clamp_defers_signed_zero_ties_and_nonfinite_input(lo, hi):
    proc, step = _describe("proc-clamp", [4], min=lo, max=hi)
    assert step.operation == ClampOp(proc._min_values, proc._max_values)
    obs = REGISTRY["obs-actions"]()
    source = np.array([-2.0, 2.0, 0.25, 0.125], np.float32)
    obs.set_data(source)
    plan = _kernel.native.Plan((("clip", "proc-clamp", proc, ((obs, 0, 0),), [None]),), (_operation(step),))
    out = proc.output_buffers[0]
    expected = np.empty_like(out)
    for last, direct in ((0.125, 1), (-0.0, 0)):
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


@pytest.mark.skipif(_kernel.native is None, reason="optional native plan")
def test_live_bound_edits_and_mismatched_kernel():
    proc, step = _describe("proc-clamp", [2], min=-1, max=1)
    obs = REGISTRY["obs-actions"]()
    source = np.array([0.0, 0.5], np.float32)
    obs.set_data(source)
    record = ("clip", "proc-clamp", proc, ((obs, 0, 0),), [None])
    plan = _kernel.native.Plan((record,), (_operation(step),))
    for _ in range(3):
        plan.run(Frame(0.02, 0, 0), None)
    assert plan.stats["native"] == 1
    proc._min_values[:] = [2, np.nan]
    plan.run(Frame(0.02, 0.02, 1), None)
    expected = source.clip(proc._min_values, proc._max_values)
    np.testing.assert_array_equal(proc.output_buffers[0], expected)
    assert plan.stats["fallback"] == 1
    with pytest.raises(TypeError, match="does not match"):
        _kernel.native.Plan((record,), ((*_operation(step)[:4], ("observation",)),))
