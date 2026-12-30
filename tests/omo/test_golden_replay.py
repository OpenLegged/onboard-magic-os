"""Replay the browser-frozen processor traces through botlab-python's plan executor.

``tests/fixtures/processors.json`` is a byte-for-byte copy of botlab-python's
native-runtime fixture exported from BotLab's TypeScript processors. Each
case becomes a small plan whose target node is the recorded processor.
The plan is compiled with the executor OMO runs in production, stepped with the
recorded float32 inputs, and compared value by value with the recorded outputs.
"""

from __future__ import annotations

from contextlib import closing

import numpy as np
import pytest
from botlab.compat import zip

from scripts.processor_replay import CASES, GOLDEN, neutral_inputs, replay


def test_the_fixture_is_the_frozen_bp_browser_trace():
    assert GOLDEN["version"] == 1
    assert len(CASES) == 65


@pytest.mark.parametrize(
    "case",
    CASES,
    ids=[f"{index:02d}-{case['type']}" for index, case in enumerate(CASES)],
)
def test_executor_replays_the_browser_trace(case, tmp_path):
    type_name = case["type"]
    with neutral_inputs(), closing(replay(case, tmp_path)) as frames:
        for step_index, (recorded, actual) in enumerate(frames):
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
