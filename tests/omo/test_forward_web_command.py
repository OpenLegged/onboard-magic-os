"""Original JSON is eligible only if the web relay has nothing to sanitize."""

import json
from dataclasses import replace

import pytest

from omo import transport
from omo.contract import CommandFrame

FRAME = CommandFrame("sim", 1, "session", "c", "task", 1, 0.04,
                     mode="botlab", output={"ctrl": [0.25]})
DISPLAY = {"calls": 1, "inference_ms": 0.4, "compute_ms": 2.5, "receipt_ms": None,
           "metrics": {"score": 2}, "readback": {"speed": 0.5}}


def decode(text):
    frame, display, reusable = transport.decode_relay_command(text)
    assert (frame, display) == transport.decode_web_command(text)
    if reusable:
        assert json.loads(text) == json.loads(transport.encode_frame(frame, telemetry=display))
    return reusable


@pytest.mark.parametrize("display", [
    None, DISPLAY,
    {**DISPLAY, "receipt_ms": 3, "claimedKeys": ["KeyW"],
     "decisions": [{"nodeId": "n", "stateCode": 1, "elapsedSteps": 2, "simTime": 0.04}],
     "sceneEvents": [{"name": "scored", "data": [1.5]}]},
])
def test_ordinary_controls_can_forward_the_original_text(display):
    assert decode(transport.encode_frame(FRAME, telemetry=display)) is True
    pd = {"target": [1.0], "kps": [2.0], "kds": [0.1], "effortMin": [-5], "effortMax": [5],
          "ctrlIndices": [0], "qposIndices": [0], "qvelIndices": [0]}
    frame = replace(FRAME, output={"substepPd": pd})
    assert decode(transport.encode_frame(frame, telemetry=display)) is True


@pytest.mark.parametrize("changes", [
    {"extra": 42}, {"target_id": "other"}, {"sequence": True}, {"generation": -1},
    {"kind": "unknown"}, {"expires_at": None}, {"mode": "effort"}, {"targets": None},
    {"output": None}, {"output": {"ctrl": [1], "unknown": 1}}, {"output": {"ctrl": None}},
    {"telemetry": None}, {"telemetry": {**DISPLAY, "extra": 1}},
    {"telemetry": {**DISPLAY, "claimedKeys": []}}, {"telemetry": {**DISPLAY, "calls": -1}},
    {"telemetry": {**DISPLAY, "decisions": [{"nodeId": "missingFields"}]}},
    {"telemetry": {k: v for k, v in DISPLAY.items() if k != "receipt_ms"}},
])
def test_incomplete_extra_or_normalized_fields_prevent_reuse(changes):
    document = json.loads(transport.encode_frame(FRAME))
    assert decode(json.dumps({**document, **changes})) is False


def test_stop_unknown_formats_and_shadowed_fields_are_never_reused():
    stop = replace(FRAME, kind="stop", mode="", output=None, expires_at=float("inf"))
    assert decode(transport.encode_frame(stop)) is False
    command = transport.encode_frame(FRAME, telemetry=DISPLAY)
    for text in ("", "null", "[]", "{}", command[:-1],
                 command.replace('"ctrl":', '"ctrl":[1e400],"ctrl":'),
                 command.replace('"calls":', '"calls":2,"calls":'),
                 command.replace("0.4", "1e400"),
                 command.replace('"calls":', '"sceneEvents":[{"x":1e400}],"calls":')):
        assert decode(text) is False


def test_nonfinite_event_does_not_drop_valid_metrics_or_block_control():
    text = transport.encode_frame(FRAME, telemetry=DISPLAY)
    text = text.replace('"calls":', '"sceneEvents":[{"data":{"speed":1e400}}],"calls":')
    frame, display, reusable = transport.decode_relay_command(text)
    assert not reusable and frame == FRAME and display == DISPLAY
    assert transport.decode_web_command(transport.encode_frame(frame, telemetry=display)) == (FRAME, DISPLAY)
