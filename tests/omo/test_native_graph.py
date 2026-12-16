"""Exercise the Python and C++ schedulers with the same mutable processors.

The C++ scheduler is OMO's plan kernel on botlab-python's ``PlanExecutor``
(``omo._kernel.install`` attaches it); the Python one is the executor with no
kernel registered. Both must run the same graph the same way.
"""

import gc
import sys
import weakref
from collections import UserDict

import pytest
from botlab._runtime import _executor

from omo import _kernel


@pytest.fixture(params=("python", "native"))
def scheduler(request):
    """Run a test once on Python, once through the C++ kernel when it is built."""
    from botlab._runtime._executor import register_plan_kernel, registered_plan_kernel

    previous = registered_plan_kernel()
    if request.param == "python":
        register_plan_kernel(None)
    elif _kernel.native is None:
        pytest.skip("build the optional OMO extension to test native dispatch")
    else:
        _kernel.install()
    yield request.param
    register_plan_kernel(previous)


def stats(plan):
    """Dispatch counts of the kernel's last successful step on ``plan``."""
    kernel = _kernel._kernel
    runner = kernel.runner(plan.kernel.description) if kernel is not None else None
    return None if runner is None else runner.stats


class Processor:
    def init(self, config, dims):
        self.output_buffers = [[0], [1]]
        self.calls = []

    def compute(self, inputs, *args):
        self.calls.append((inputs, args))
        self.output_buffers = ([len(self.calls)], [object()])


@pytest.fixture
def native_kernel():
    """The C++ kernel attached for a test that is about what it executes."""
    from botlab._runtime._executor import register_plan_kernel, registered_plan_kernel

    if _kernel.native is None:
        pytest.skip("build the optional OMO extension to test native dispatch")
    previous = registered_plan_kernel()
    _kernel.install()
    yield _kernel._kernel
    register_plan_kernel(previous)


def compile_graph():
    return _executor.PlanExecutor({"source": Processor, "out-scope": Processor})


@pytest.fixture
def graph(scheduler):
    plan = compile_graph()
    plan.compile(
        [{"id": "a", "type": "source"}, {"id": "b", "type": "out-scope"}],
        [
            {"id": "secondary", "source": "a", "target": "b", "sourcePort": "out-1", "targetPort": "in-2"},
            {"id": "primary", "source": "a", "target": "b"},
        ],
    )
    return plan


def test_current_slots_sparse_inputs_and_dynamic_frame_dispatch(graph):
    plan, source, sink = graph, graph.get_processor("a"), graph.get_processor("b")
    first, second, frame = UserDict(), {}, object()
    source.uses_frame = True
    plan.step(first, frame)
    assert source.calls[0] == ([], (frame,))
    assert sink.calls[0] == ([first["a"], None, first["a_out-1"]], ())
    assert first["b_in-2"] is first["a_out-1"] is source.output_buffers[1]
    assert first["b_in-0"] is first["a"] is first["b_in"]
    assert first["b"] is sink.output_buffers[0]

    source.uses_frame = False
    sink.uses_frame = True
    sink.compute = lambda inputs, f: sink.calls.append((inputs, (f,)))
    plan.step(second, frame)
    assert source.calls[1] == ([], ())
    assert source.calls[0][0] is not source.calls[1][0]
    assert sink.calls[1][0] is sink.calls[0][0]
    assert sink.calls[1][1] == (frame,)
    assert second["a"] is second["b_in"] is sink.calls[1][0][0]
    assert second["a_out-1"] is not first["a_out-1"]


def test_shortened_buffers_or_inputs_fail_outside_compute(graph):
    plan, source, sink = graph, graph.get_processor("a"), graph.get_processor("b")
    plan.step()
    sink.calls[0][0].clear()
    with pytest.raises(IndexError):
        plan.step()
    source.compute = lambda _: setattr(source, "output_buffers", [])
    with pytest.raises(IndexError):
        plan.step()


def test_errors_preserve_node_identity_cause_and_interrupts(graph):
    plan, source = graph, graph.get_processor("a")
    error = RuntimeError("bad frame")

    class Flag:
        def __bool__(self):
            raise error

    source.uses_frame = Flag()
    plan.step()  # A missing frame does not consult uses_frame.
    try:
        raise RuntimeError("outer")
    except RuntimeError:
        with pytest.raises(ValueError, match=r"Node a \(source\) compute failed: bad frame") as caught:
            plan.step(frame=object())
    assert caught.value.__cause__ is error
    assert caught.value.__context__ is error
    assert error.__traceback__ is not None

    def stop(_):
        raise KeyboardInterrupt

    source.compute = stop
    with pytest.raises(KeyboardInterrupt):
        plan.step()


def test_dispose_from_a_callback_keeps_only_the_running_schedule(graph):
    plan, source, sink = graph, graph.get_processor("a"), graph.get_processor("b")
    source.compute = lambda _: plan.dispose()
    plan.step(frame=object())
    assert len(sink.calls) == 1
    plan.step()
    assert len(sink.calls) == 1
    assert plan.get_processor("a") is None


def test_no_processor_reference_retained_by_dispatch(graph):
    ref = weakref.ref(graph.get_processor("a"))
    for _ in range(50):
        graph.step({}, frame=object())
    graph.dispose()
    gc.collect()
    assert ref() is None


@pytest.mark.skipif(_kernel.native is None, reason="optional extension not built")
def test_native_contract_rejects_malformed_schedules():
    run = _kernel.native.run_graph
    source = Processor()
    source.init({}, [])
    for bad in ([], (None,), ((1, 2),), (("a", "source", source, [], []),)):
        with pytest.raises(TypeError):
            run(bad, None, None)
    for link in ((source, 0), (source, True, 0), (source, 0, -1), (source, -1, 0), (source, 0, 10**60)):
        with pytest.raises((TypeError, IndexError, OverflowError)):
            run((("b", "out-scope", source, (link,), [None]),), None, None)
    with pytest.raises(TypeError):
        run((), None, None, (None,))


@pytest.fixture
def signal(native_kernel):
    np = pytest.importorskip("numpy")
    from botlab._runtime._processors._math import MathProcessor
    from botlab._runtime._processors._motion_reference import MotionSampleProcessor

    plan = _executor.PlanExecutor({
        "src": Processor, "proc-math": MathProcessor, "proc-motion-sample": MotionSampleProcessor,
    })
    data = {
        "frame_count": 3, "body_count": 1, "dof_count": 3, "fps": 2.,
        "joint_position": np.arange(9), "joint_velocity": np.zeros(9),
        "body_position": np.zeros(9), "body_quaternion": [1., 0., 0., 0.] * 3,
        "body_linear_velocity": np.zeros(9), "body_angular_velocity": np.zeros(9),
    }
    plan.compile([
        {"id": "x", "type": "src"},
        {"id": "t", "type": "proc-math", "data": {"operation": "affine", "scale": .5, "offset": .25}},
        {"id": "y", "type": "proc-motion-sample", "data": {
            "motionPath": "sample", "motionData": data,
            "channel": "joint_position", "indices": [1, 2], "interpolation": "nearest",
        }},
    ], [{"id": "xt", "source": "x", "target": "t"}, {"id": "ty", "source": "t", "target": "y"}],
        observed_node_ids=["y"])
    source = plan.get_processor("x")
    source.compute = lambda inputs: None
    source.output_buffers = [np.zeros(1, np.float32)]
    described = [step.operation is not None for step in plan.description.steps]
    assert described == [False, True, True]
    assert plan.kernel.accelerated and plan.kernel.reason is None
    return plan, source, plan.get_processor("t"), plan.get_processor("y")


def test_fused_slots_boundaries_and_trace(signal):
    import numpy as np

    plan, source, time, sample = signal
    calls = []
    methods = (time.compute.__code__, sample.compute.__code__)
    previous = sys.getprofile()
    try:
        sys.setprofile(lambda frame, event, arg: calls.append(frame.f_code)
                       if event == "call" and frame.f_code in methods else None)
        for x, expected in [(-10, [1, 2]), (0, [4, 5]), (1, [7, 8]), (100, [7, 8])]:
            source.output_buffers = [np.array([x], np.float32)]
            time.output_buffers = [np.empty(1, np.float32)]
            sample.output_buffers = [np.empty(2, np.float32)]
            plan.step(frame={})
            assert sample.output_buffers[0].tolist() == expected
        assert not calls
        trace = {}
        plan.step(trace)
        assert calls == list(methods)
    finally:
        sys.setprofile(previous)
    assert trace["t"] is time.output_buffers[0] is trace["y_in"]
    assert trace["y"] is sample.output_buffers[0]


def test_fused_plan_observes_mutation_and_exceptions(signal):
    import numpy as np

    plan, source, time, sample = signal
    sample._motion.fps = 1.
    plan.step()
    assert sample.output_buffers[0].tolist() == [1, 2]
    time._offset = 1.
    plan.step()
    assert sample.output_buffers[0].tolist() == [4, 5]
    time.compute = lambda inputs: time.output_buffers[0].fill(2.)
    plan.step()
    assert sample.output_buffers[0].tolist() == [7, 8]
    del time.compute
    source.output_buffers = [np.array([np.nan], np.float32)]
    with pytest.raises(ValueError, match="Node y .*time input must be finite"):
        plan.step()
    source.output_buffers = [np.zeros(2, np.float32)]
    with pytest.raises(ValueError, match="Node t .*input length changed"):
        plan.step()


def test_fused_plan_falls_back_for_changed_layouts_and_sampling(signal):
    import numpy as np

    plan, _, time, sample = signal
    original = sample.output_buffers[0]
    backing = np.zeros(4, dtype=np.float32)
    sample.output_buffers[0] = backing[::2]
    plan.step()
    assert backing.tolist() == [4., 0., 5., 0.]
    sample.output_buffers[0] = original
    sample._frame_coordinate = lambda t, motion: 2.
    plan.step()
    assert original.tolist() == [7., 8.]
    del sample._frame_coordinate
    time.output_buffers[0].flags.writeable = False
    with pytest.raises(ValueError, match="Node t .*read-only"):
        plan.step()
