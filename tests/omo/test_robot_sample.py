import json
import math
from pathlib import Path

import pytest

from omo.wire import robot_sample
from tests.omo.robot_samples import decode_frame

GOLDEN = Path(__file__).parent / "fixtures" / "robot_sample.json"
SAMPLE = {
    "time": 12.5, "calibrated": True, "warnings": ["clock"], "available": True,
    "joint_coordinates": "calibrated",
    "joints": {"hip": {"position": 0.1, "velocity": -2.0, "effort": 3.5},
               "膝": {"position": 1e-9, "velocity": 0.0, "effort": -0.0}},
    "imu": {"orientation": [1.0, 0.0, 0.0, 0.0]},
    "command": {"mode": "position_pd", "time": 1.0, "period": 0.02, "targets": {
        "hip": {"position": 0.2, "velocity": 0.0, "kp": 20.0, "kd": 0.5, "effort": 0, "reference": 0.3},
        "膝": {"effort": 4.25}}},
    "telemetry": {"metrics": {"a": 1.0}, "readback": {}},
}
STREAM = "0123456789abcdef"


def test_binary_sample_says_what_the_json_line_says():
    body = robot_sample.body(robot_sample.line(SAMPLE) + "\n")
    stream, sample = decode_frame(robot_sample.frame(STREAM, body))
    assert stream == STREAM
    assert sample == json.loads(json.dumps(SAMPLE))


def test_sample_without_a_command_and_head_replacement():
    sample = {key: value for key, value in SAMPLE.items() if key not in ("command", "telemetry")}
    body = robot_sample.encode(sample)
    head, at = robot_sample.head(body)
    assert robot_sample.positions(body, head["joints"], at) == {"hip": 0.1, "膝": 1e-9}
    head["imu_required"] = False
    assert decode_frame(robot_sample.frame(STREAM, robot_sample.replace_head(body, head)))[1] == {
        **sample, "imu_required": False}


@pytest.mark.parametrize("value", [math.nan, math.inf])
def test_a_number_that_is_not_finite_is_never_sent(value):
    joints = {"hip": {"position": value, "velocity": 0.0, "effort": 0.0}}
    with pytest.raises(ValueError):
        robot_sample.encode({**SAMPLE, "joints": joints})


def test_golden_frame_is_the_one_botlab_reads():
    golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
    assert golden == {"stream": STREAM, "sample": json.loads(json.dumps(SAMPLE)),
                      "frame": robot_sample.frame(STREAM, robot_sample.encode(SAMPLE)).hex()}
