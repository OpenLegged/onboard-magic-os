"""Compiled stateful steps must share reset and fallback state with Python.

History and PD nodes run in C++ when the OMO kernel takes the plan; whatever
happens to them (reset, a changed input, a rejected torque) must leave the
processor in the state its Python ``compute`` would have.
"""

import numpy as np
import pytest
from botlab._runtime._executor import PlanExecutor
from botlab._runtime._processors._pd import PDProcessor
from botlab._runtime._processors._temporal import HistoryProcessor

from omo._kernel import native

from .test_native_graph import native_kernel as native_kernel  # noqa: F401
from .test_native_graph import stats

pytestmark = pytest.mark.skipif(native is None, reason="optional extension not built")


@pytest.fixture(autouse=True)
def attached(native_kernel):
    """Every plan here is compiled with the C++ kernel attached."""
    return native_kernel


def _plan(kind, config, count):
    class Signals:
        def init(self, config, dims):
            self.output_buffers = [np.zeros(2, np.float32) for _ in range(count)]

        def compute(self, inputs):
            pass

    executor = PlanExecutor({
        "src": Signals, "proc-history": HistoryProcessor, "proc-pd": PDProcessor,
    })
    executor.compile(
        [{"id": "x", "type": "src"}, {"id": "y", "type": kind, "data": config}],
        [
            {"id": str(i), "source": "x", "target": "y",
             "sourcePort": f"out-{i}", "targetPort": f"in-{i}"}
            for i in range(count)
        ],
        observed_node_ids=["y"],
    )
    return executor, executor.get_processor("x").output_buffers, executor.get_processor("y")


def _same_history(actual, expected):
    assert actual._step_count == expected._step_count
    assert actual._cursor == expected._cursor
    assert actual._has_sample is expected._has_sample
    assert actual._ring.tobytes() == expected._ring.tobytes()
    assert actual.output_buffers[0].tobytes() == expected.output_buffers[0].tobytes()


@pytest.mark.parametrize("size,stride,fill", [(1, 1, None), (4, 2, None), (3, 3, [-0., 7.])])
def test_history_sampling_wrap_reset_and_interleaved_fallback(size, stride, fill):
    config = {"stackSize": size, "sampleDecimation": stride, "initialFillValue": fill}
    plan, signals, node = _plan("proc-history", config, 1)
    reference = HistoryProcessor()
    reference.init(config, [2])
    for i in range(32):
        if i == 19:
            plan.reset()
            reference.reset()
            _same_history(node, reference)
        signals[0] = np.array([i, -float(i)], np.float32)
        if i == 6:
            signals[0] = np.array([i, 0., -i, 0.], np.float32)[::2]
        if i == 9:
            node.output_buffers[0] = np.empty(2 * size, np.float32)
        plan.step()
        reference.compute(signals)
        _same_history(node, reference)
        assert stats(plan)["native"] == int(i != 6)


def test_history_rejected_input_does_not_advance():
    plan, signals, node = _plan("proc-history", {"stackSize": 3}, 1)
    signals[0] = np.ones(1, np.float32)
    with pytest.raises(ValueError, match="input length 1 does not match itemSize 2"):
        plan.step()
    assert not node._has_sample and node._step_count == node._cursor == 0
    signals[0] = np.ones(2, np.float32)
    plan.step()
    assert node._cursor == node._step_count == 1
    assert np.all(node._ring == 1.)


def test_history_custom_gather_keeps_python_order():
    config = {"stackSize": 3, "order": "newest-first"}
    plan, signals, node = _plan("proc-history", config, 1)
    for i in (1., 2., 3.):
        signals[0][:] = [i, -i]
        plan.step()
    assert stats(plan)["native"] == 0
    assert node.output_buffers[0].tolist() == [3., -3., 2., -2., 1., -1.]


def test_position_pd_tracks_live_gains_reset_and_failed_math():
    config = {"kps": [4., 2.], "kds": [2., .5], "effortLimit": [2.]}
    plan, signals, node = _plan("proc-pd", config, 3)
    reference = PDProcessor()
    reference.init(config, [2, 2, 2])
    for i in range(6):
        signals[0] = np.array([.25, -1.25 * i], np.float32)
        signals[1][:] = [-.125, i]
        signals[2][:] = [.25, 0.]
        if i == 2:
            node._controller.update_gains(kps=[2., .25])
            reference._controller.update_gains(kps=[2., .25])
        if i == 4:
            plan.reset()
            reference.reset()
            assert not np.any(node._target_dof_pos)
        reference.compute(signals)
        plan.step()
        assert stats(plan)["native"] == 1
        assert node._target_dof_pos.tobytes() == reference._target_dof_pos.tobytes()
        assert node.output_buffers[0].tobytes() == reference.output_buffers[0].tobytes()

    previous = node.output_buffers[0].copy()
    signals[0][:] = [4., np.nan]
    with pytest.raises(ValueError, match=r"computed tau\[1\] is not finite"):
        plan.step()
    # Python stores the new target before rejecting a non-finite torque.
    assert node._target_dof_pos.tobytes() == signals[0].tobytes()
    assert node.output_buffers[0].tobytes() == previous.tobytes()


def test_position_pd_alias_observes_target_write_before_reading_qpos():
    config = {"kps": [1., 1.], "kds": [0., 0.], "effortLimit": [20.]}
    plan, signals, node = _plan("proc-pd", config, 3)
    signals[0][:] = [2., -7.]
    signals[1] = node._target_dof_pos.view()
    plan.step()
    assert stats(plan)["native"] == 0
    assert signals[1].tolist() == [2., -7.]
    assert node.output_buffers[0].tolist() == [0., 0.]


def test_pd_dynamic_blend_and_external_gains_advance_once():
    config = {"kps": [1., 1.], "kds": [0., 0.], "effortLimit": [20.]}
    plan, signals, node = _plan("proc-pd", config, 3)
    node._target_blend_steps = 3  # An assumption changes after compilation.
    signals[0][:] = [4., 8.]
    for i in range(3):
        plan.step()
        assert stats(plan)["native"] == 0
        assert node._target_blend_step == i + 1
        assert node.output_buffers[0].tolist() == [i * 2., i * 4.]

    plan, signals, node = _plan("proc-pd", dict(config, kpsInputSlot=3), 4)
    signals[0][:] = [2., 3.]
    signals[3][:] = [5., 4.]
    plan.step()
    assert stats(plan)["native"] == 0
    assert node.output_buffers[0].tolist() == [10., 12.]


@pytest.mark.parametrize("mode,count", [("velocity", 2), ("effort", 1)])
def test_non_position_pd_preserves_existing_processor(mode, count):
    config = {"pdType": mode, "effortLimit": [10.]}
    if mode == "velocity":
        config["kps"] = [3., 5.]
    plan, signals, node = _plan("proc-pd", config, count)
    signals[0][:] = [2., -15.]
    if mode == "velocity":
        signals[1][:] = [1., 0.]
    plan.step()
    assert stats(plan)["native"] == 0
    assert node.output_buffers[0].tolist() == [3. if mode == "velocity" else 2., -10.]
