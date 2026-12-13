"""Exercise the public Python node contract independently of graph scheduling."""

import asyncio

import numpy as np
import pytest

from botlab import UserInput, compute, user_input
from botlab import _host as botlab_host
from botlab._runtime import _command_input, _observations


@pytest.fixture
def operations(monkeypatch):
    registered = {}

    def register(name, step, reset):
        registered[name] = (step, reset)

    monkeypatch.setattr(botlab_host, "registerComputation", register)
    return registered


def test_branches_share_async_output_and_reset(operations):
    calls = []

    async def run(inputs, frame):
        calls.append(frame.index)
        inputs["pose"][0] += 1
        return {"y": [frame.dt], "x": inputs["pose"]}

    outputs = compute("state", inputs={"pose": user_input([])}, outputs={"x": 84, "y": 1},
                      run=run, reset=lambda: calls.append("reset"))
    assert outputs["x"]._node is outputs["y"]._node
    execute, reset = operations["state"]
    vector = np.zeros(84, dtype=np.float32)
    reset()
    reset()
    first = asyncio.run(execute([vector], .02, 0., 0))
    assert execute([vector], .02, 0., 0) is first
    assert first[0][0] == 1.0 and vector[0] == 0.0 and first[1] == [.02]
    asyncio.run(execute([vector], .02, .02, 1))
    reset()
    asyncio.run(execute([vector], .02, 0., 0))
    assert calls == ["reset", 0, 1, "reset", 0]


@pytest.mark.parametrize("invalid", [None, {"other": [1.]}, {"x": []}, {"x": [float("nan")]}])
def test_output_keys_width_and_finiteness(operations, invalid):
    compute("state", inputs={"keys": user_input([])}, outputs={"x": 1}, run=lambda *args: invalid)
    step, _ = operations["state"]
    with pytest.raises(ValueError, match="state"):
        step([[0.] * 84], .02, 0., 0)


def test_async_reset_cannot_leak_across_episodes(operations):
    async def restart():
        pass

    compute("state", inputs={"keys": user_input([])}, outputs={"x": 1}, run=lambda *_: {}, reset=restart)
    with pytest.raises(TypeError, match="synchronous"):
        operations["state"][1]()


def test_keyboard_and_gamepad_inputs_are_frozen_and_scoped(monkeypatch):
    pads = [
        {"index": 3, "connected": True, "axes": [2.5], "buttons": [{"pressed": False, "value": .7}]},
        {"index": 2, "connected": False},
        {"index": 1, "connected": True, "axes": [-.5], "buttons": []},
    ]
    monkeypatch.setitem(_command_input._INPUT, "gamepads", pads)
    monkeypatch.setitem(_command_input._INPUT, "pressed_keys", frozenset(["KeyT"]))
    keys = ["t", "m", "t"]
    config = user_input(keys)._data
    data = _observations._read_user_input({"nodeData": config})
    assert config["keys"] == ["t", "m"]
    assert len(data) == config["dim"] == 86
    sample = UserInput(data, keys)
    data[:] = 0
    assert sample.key_pressed("t") and not sample.key_pressed("m")
    with pytest.raises(ValueError, match="not connected"):
        sample.key_pressed("s")
    assert sample.gamepad_axis(0) == -.5
    assert sample.gamepad_axis(0, gamepad=1) == 1.
    assert sample.gamepad_pressed(0, gamepad=1)
    assert sample.gamepad_axis(3, gamepad=3) == 0.
    with pytest.raises(ValueError, match="out of range"):
        sample.gamepad_pressed(17)
