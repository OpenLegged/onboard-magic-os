"""Replay the browser-frozen processor traces through botlab-python's plan executor.

``tests/fixtures/processors.json`` is a byte-for-byte copy of botlab-python's
native-runtime fixture exported from BotLab's TypeScript processors. Each of
its 61 cases becomes a small plan whose target node is the recorded processor.
The plan is compiled with the executor OMO runs in production, stepped with the
recorded float32 inputs, and compared value by value with the recorded outputs.
"""

from __future__ import annotations

import base64
import json
from pathlib import Path

import numpy as np
import pytest
from botlab import Frame, command_input, load_motion
from botlab.compat import zip
from botlab.control_plan import build_registry
from botlab.plan_kernel import PlanExecutor

FIXTURE = Path(__file__).parents[1] / "fixtures/processors.json"
GOLDEN = json.loads(FIXTURE.read_text(encoding="utf-8"))
CASES = GOLDEN["cases"]
REGISTRY = build_registry()

def _target_id(case):
    return f"golden:{case['type']}"


def _case_plan(case, tmp_path):
    """Build the plan that replays one golden case.

    Each recorded input is declared at an ``obs-constant`` source so the
    executor infers the target's input slots exactly like a real plan. The
    ``proc-signal-receive`` trace expects the signal-label virtual edge, so it
    is paired with a sender carrying the same label; the sender passes the
    recorded inputs through unchanged.
    """
    type_name = case["type"]
    config = dict(case["config"])
    config["nodeType"] = type_name
    assets = case.get("motionAssets")
    if assets:
        folder = tmp_path / f"motion-{type_name}"
        folder.mkdir(parents=True, exist_ok=True)
        for name, encoded in assets.items():
            (folder / name).write_bytes(base64.b64decode(encoded))
        config["motionData"] = load_motion(folder)

    nodes = []
    edges = []
    for index, dim in enumerate(case["inputDims"]):
        node_id = f"golden:src{index}"
        nodes.append({"id": node_id, "type": "obs-constant", "data": {"dim": dim}})
        target_port = f"in-{index}"
        if type_name == "proc-signal-receive":
            assert index == 0
            sender_id = "golden:sender"
            nodes.append({
                "id": sender_id,
                "type": "proc-signal-send",
                "data": {"signalLabel": config["signalLabel"]},
            })
            edges.append({
                "id": f"golden:src{index}->sender",
                "source": node_id,
                "target": sender_id,
                "targetPort": "in-0",
            })
        else:
            edges.append({
                "id": f"golden:src{index}->target",
                "source": node_id,
                "target": _target_id(case),
                "targetPort": target_port,
            })
    nodes.append({"id": _target_id(case), "type": type_name, "data": config})
    return nodes, edges


def _compile(case, tmp_path):
    nodes, edges = _case_plan(case, tmp_path)
    executor = PlanExecutor({**REGISTRY})
    executor.compile(nodes, edges, observed_node_ids=[_target_id(case)])
    return executor


@pytest.fixture(autouse=True)
def neutral_inputs():
    """The golden traces were recorded with no keyboard or gamepad input."""
    from botlab._runtime._processors._python import (
        clear_graph_computations,
        register_graph_computation,
    )

    # Use the same project callback as BotLab's processorGoldenExport test.
    register_graph_computation(
        "echo_with_frame",
        lambda inputs, frame: [inputs[0], np.array([frame.index], dtype=np.float32)],
        reset=lambda: None,
    )
    previous = command_input.set_input_snapshot(())
    try:
        yield
    finally:
        command_input.restore_input_snapshot(previous)
        clear_graph_computations()


def test_the_fixture_is_the_frozen_bp_browser_trace():
    assert GOLDEN["version"] == 1
    assert len(CASES) == 61


@pytest.mark.parametrize(
    "case",
    CASES,
    ids=[f"{index:02d}-{case['type']}" for index, case in enumerate(CASES)],
)
def test_executor_replays_the_browser_trace(case, tmp_path):
    type_name = case["type"]
    target_id = _target_id(case)
    executor = _compile(case, tmp_path)
    try:
        processor = executor.get_processor(target_id)
        for step_index, recorded in enumerate(case["steps"]):
            for index, values in enumerate(recorded["inputs"]):
                assert len(values) == case["inputDims"][index]
                source = executor.get_processor(f"golden:src{index}")
                source.set_data(np.asarray(values, dtype=np.float32))
            executor.step(frame=Frame(0.02, step_index * 0.02, step_index))
            actual = [np.asarray(buffer) for buffer in processor.output_buffers]
            expected = [np.asarray(values) for values in recorded["outputs"]]
            assert len(actual) == len(expected)
            for slot, (actual_slot, expected_slot) in enumerate(zip(actual, expected, strict=True)):
                assert actual_slot.shape == expected_slot.shape, (
                    f"{type_name} step {step_index} slot {slot} shape"
                )
                np.testing.assert_allclose(
                    actual_slot,
                    expected_slot,
                    rtol=0,
                    atol=1e-9,
                    err_msg=f"{type_name} step {step_index} slot {slot}",
                )
    finally:
        executor.dispose()
