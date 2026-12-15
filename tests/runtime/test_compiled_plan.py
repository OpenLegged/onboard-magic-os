"""Whole-plan execution across native operators and a real model processor."""

import gc
import weakref
from types import SimpleNamespace

import numpy as np
import pytest

from botlab._compat import zip
from botlab._runtime import _executor
from botlab._runtime._observations import ObservationProcessor
from botlab._runtime._processors import _math, _parts
from botlab._runtime._processors._model import ModelProcessor
from botlab._runtime._processors._output import ActionHookProcessor
from botlab._runtime._processors._temporal import HistoryProcessor
from botlab.sdk._runtime_types import Frame
from tests.runtime.test_processors_model import _FakeNodeArg, _FakeSession

pytestmark = pytest.mark.skipif(_executor.native is None, reason="optional extension not built")


def _graph(decimation=1):
    # Keep ModelProcessor's input handling, output slots and reset semantics.
    # Only the final ONNX session is a stand-in.
    session = _FakeSession(
        [_FakeNodeArg("obs", [1, 15])], [_FakeNodeArg("action", [1, 5])],
        output_fn=lambda names, feeds: [feeds["obs"][:, -5:] * 2],
    )
    pool = SimpleNamespace(get=lambda *args: session)
    executor = _executor.PlanExecutor({
        "obs-constant": ObservationProcessor, "proc-clock": _math.ClockProcessor,
        "proc-math": _math.MathProcessor, "proc-reorder": _parts.ReorderProcessor,
        "proc-mux": _parts.MuxProcessor, "proc-history": HistoryProcessor,
        "model-onnx": lambda: ModelProcessor(pool), "proc-action-hook": ActionHookProcessor,
        "proc-clamp": _math.ClampProcessor,
    })
    nodes = [
        {"id": "x", "type": "obs-constant", "data": {"dim": 4}},
        {"id": "clock", "type": "proc-clock", "data": {"unit": "seconds"}},
        {"id": "scale", "type": "proc-math", "data": {
            "operation": "affine", "scale": [.1, -1.25, .75, 2.5], "offset": .125,
        }},
        {"id": "pick", "type": "proc-reorder", "data": {"indices": [3, 1, 3, 2]}},
        {"id": "join", "type": "proc-mux", "data": {"channels": 2}},
        {"id": "history", "type": "proc-history", "data": {"stackSize": 3}},
        {"id": "policy", "type": "model-onnx", "data": {
            "modelPath": "fake.onnx", "controlDecimation": decimation,
        }},
        {"id": "hook", "type": "proc-action-hook"},
        {"id": "limit", "type": "proc-clamp", "data": {"min": -2, "max": 2}},
    ]
    edges = [
        {"id": "a", "source": "x", "target": "scale"},
        {"id": "b", "source": "scale", "target": "pick"},
        {"id": "c", "source": "pick", "target": "join", "targetPort": "in-1"},
        {"id": "d", "source": "clock", "target": "join", "targetPort": "in-0"},
        {"id": "e", "source": "join", "target": "history"},
        {"id": "f", "source": "history", "target": "policy"},
        {"id": "g", "source": "policy", "target": "hook"},
        {"id": "h", "source": "hook", "target": "limit"},
    ]
    executor.compile(nodes, edges, observed_node_ids=["limit"])
    return executor, session


def _output(executor, name):
    return executor.get_processor(name).output_buffers[0]


def _step(executor, index, values, trace=None):
    executor.get_processor("x").set_data(np.asarray(values, np.float32))
    executor.step(trace, frame=Frame(.02, index * .02, index))


def test_compiled_and_numpy_plans_match_at_every_boundary(monkeypatch):
    inputs = np.random.default_rng(127).normal(size=(12, 4)).astype(np.float32)

    def replay(executor):
        for index, values in enumerate(inputs):
            _step(executor, index, values)
            yield {name: _output(executor, name).tobytes() for name in (
                "x", "clock", "scale", "pick", "join", "history", "policy", "hook", "limit",
            )}

    with monkeypatch.context() as patch:
        for module in (_executor, _math, _parts):
            patch.setattr(module, "native", None)
        reference, _ = _graph()
        assert reference._plan is None
        expected = list(replay(reference))
    executor, session = _graph()
    assert executor._plan is not None
    for result, wanted in zip(replay(executor), expected, strict=True):
        assert result == wanted
        stats = executor._plan.stats
        assert (stats["steps"], stats["native"], stats["model"], stats["fallback"]) == (9, 8, 1, 0)
    assert len(session.runs) == len(inputs)


def test_reset_restarts_model_decimation_and_clock():
    executor, session = _graph(decimation=2)
    _step(executor, 10, [0, 0, 0, 0])
    first = _output(executor, "limit").copy()
    _step(executor, 11, [1, 1, 1, 1])
    assert len(session.runs) == 1
    assert executor._plan.stats["model"] == 1  # One processor dispatch, no new inference.
    np.testing.assert_array_equal(_output(executor, "limit"), first)
    executor.reset()
    assert not _output(executor, "clock").any()
    assert not _output(executor, "policy").any()
    _step(executor, 0, [1, 1, 1, 1])
    assert len(session.runs) == 2
    np.testing.assert_array_equal(_output(executor, "history"), np.tile(_output(executor, "join"), 3))
    np.testing.assert_array_equal(_output(executor, "limit"), [0, 2, -2, 2, 1.75])


def test_live_callback_replaces_a_slot_and_trace_uses_original_processors():
    executor, session = _graph()
    _step(executor, 0, [0, 0, 0, 0])
    hook = executor.get_processor("hook")
    replacement = np.full(5, np.nan, np.float32)
    calls = []

    def callback(action):
        calls.append(action.copy())
        executor.get_processor("limit").output_buffers = [replacement]
        return -action

    hook.run = callback
    _step(executor, 25, [1, 2, 3, 4])
    assert len(calls) == 1
    np.testing.assert_array_equal(calls[0], _output(executor, "policy"))
    np.testing.assert_array_equal(replacement, [-1, -2, 2, -2, -2])
    stats = executor._plan.stats
    assert stats["fallback"] == 1 and stats["model"] == 1
    hook.run = None

    trace = {}
    _step(executor, 26, [4, 3, 2, 1], trace)
    stats = executor._plan.stats
    assert (stats["native"], stats["model"], stats["fallback"]) == (0, 0, 9)
    assert trace["scale"] is trace["pick_in"] is _output(executor, "scale")
    assert trace["join_in-1"] is trace["pick"]
    assert trace["join_in-0"] is trace["clock"]
    assert trace["join"] is trace["history_in"]
    assert trace["history"] is trace["policy_in"]
    assert trace["policy"] is trace["hook_in"]
    assert trace["hook"] is trace["limit_in"]
    assert trace["limit"] is replacement
    assert len(calls) == 1 and len(session.runs) == 3

    executor.get_processor("pick")._indices[:] = [0, 1, 2, 3]
    _step(executor, 27, [0, 0, 0, 1])
    np.testing.assert_array_equal(_output(executor, "pick"), [.125, .125, .125, 2.625])
    np.testing.assert_array_equal(_output(executor, "history")[:5], [.5, 10.125, -2.375, 10.125, 2.375])
    assert executor._plan.stats["fallback"] == 0


def test_late_failure_never_replays_a_completed_inference():
    executor, session = _graph()
    calls = []

    def callback(action):
        calls.append(action)
        return action

    executor.get_processor("hook").run = callback
    limit = _output(executor, "limit")
    limit.flags.writeable = False
    with pytest.raises(ValueError, match=r"Node limit \(proc-clamp\) compute failed") as caught:
        _step(executor, 0, [1, 2, 3, 4])
    assert isinstance(caught.value.__cause__, ValueError)
    assert len(calls) == len(session.runs) == 1
    assert executor.get_processor("history")._step_count == 1
    executor.get_processor("hook").run = None
    limit.flags.writeable = True
    _step(executor, 1, [4, 3, 2, 1])
    assert len(session.runs) == 2
    assert executor._plan.stats["fallback"] == 0


def test_dispose_releases_compiled_operands_and_replaced_buffers():
    executor, _ = _graph()
    _step(executor, 0, [1, 2, 3, 4])
    refs = [weakref.ref(executor.get_processor("scale")._scale),
            weakref.ref(executor.get_processor("policy")),
            weakref.ref(_output(executor, "x")), weakref.ref(_output(executor, "join"))]
    executor.get_processor("join").output_buffers = [np.empty(5, np.float32)]
    _step(executor, 1, [0, 0, 0, 0])
    np.testing.assert_array_equal(_output(executor, "policy")[1:], [.25] * 4)
    executor.dispose()
    assert executor._plan is None
    gc.collect()
    assert all(ref() is None for ref in refs)


def test_native_schedule_does_not_hide_callback_cycles_from_gc():
    def release_graph():
        executor, _ = _graph()
        hook = executor.get_processor("hook")
        # Like an application hook that closes over the session owning this plan.
        hook.run = lambda action: _output(executor, "policy")
        _step(executor, 0, [1, 2, 3, 4])
        return weakref.ref(executor), weakref.ref(hook), weakref.ref(_output(executor, "history"))

    refs = release_graph()
    gc.collect()
    assert all(ref() is None for ref in refs)


def test_hot_plan_observes_instance_and_class_changes_without_recompile(monkeypatch):
    executor, _ = _graph()
    plan = executor._plan
    for i in range(6):
        _step(executor, i, [2, 1, 0, 1])
    assert plan.stats["native"] == 8
    pick = executor.get_processor("pick")
    prior = pick.__dict__
    pick.__dict__ = dict(prior, _indices=np.asarray([0, 1, 2, 3], np.int64))
    _step(executor, 6, [2, 1, 0, 1])
    assert plan.stats["fallback"] == 1
    np.testing.assert_array_equal(_output(executor, "pick"), _output(executor, "scale"))
    pick.__dict__ = prior
    _step(executor, 7, [2, 1, 0, 1])
    assert plan.stats["fallback"] == 0

    def custom(self, inputs, frame):
        self.output_buffers[0].fill(frame.index)

    with monkeypatch.context() as patch:
        patch.setattr(type(pick), "uses_frame", True, raising=False)
        patch.setattr(type(pick), "compute", custom)
        _step(executor, 8, [2, 1, 0, 1])
        assert plan.stats["fallback"] == 1
        np.testing.assert_array_equal(_output(executor, "pick"), [8] * 4)
    _step(executor, 9, [2, 1, 0, 1])
    assert executor._plan is plan and plan.stats["fallback"] == 0
    np.testing.assert_array_equal(_output(executor, "pick"), _output(executor, "scale")[[3, 1, 3, 2]])


@pytest.mark.parametrize("ops", [
    (),
    ((int, None, list, (), ()),),
    ((int, None, list, (), ("bad",)),),
    ((int, None, list, (), ("clock",)),),
    ((int, None, list, (), ("motion", None, 0, 1.0, 0, 1)),),
    ((int, None, list, ((),), ("model",)),),
])
def test_plan_rejects_malformed_instructions_before_any_execution(ops):
    with pytest.raises(TypeError):
        _executor.native.Plan((("a", "b", 1, (), []),), ops)


def test_dynamic_clock_property_errors_are_not_retried():
    executor, session = _graph()
    _step(executor, 0, [1, 2, 3, 4])
    calls = []

    class ExternalFrame:
        @property
        def time(self):
            calls.append(1)
            if len(calls) == 1:
                raise ValueError("stale reading")
            return 5.0

    with pytest.raises(ValueError, match=r"Node clock .*stale reading"):
        executor.step(frame=ExternalFrame())
    assert len(calls) == 1
    assert len(session.runs) == 1
