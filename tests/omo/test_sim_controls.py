"""Only raw input snapshots can reach a simulated project's command nodes."""

import json
from contextlib import closing
from dataclasses import replace

import pytest

from omo import transport
from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.contract import IDLE, InputStatus, RobotState
from omo.sim import SimAdapter
from tests.omo.conftest import ARM_CONTROLLER, write_arm_project

pytest.importorskip("websockets")
pytest.importorskip("numpy")

KEYS = {"type": "keys", "pressed": ["KeyX"]}
PAD = {"type": "gamepad", "pads": [{
    "id": "controller", "index": 0, "connected": True, "axes": [0.5, 0.0],
    "buttons": [{"pressed": True, "value": 1.0}],
}]}
TOUCH = {"type": "touch", "active": True, "pressed": ["accelerator"]}
SAMPLE = RobotState("sim", 1, 0, 0.0, IDLE, (), (InputStatus("joint_state", True),),
                    qpos=(0.0,), qvel=(0.0,), controls=(KEYS, PAD, TOUCH))


def test_snapshot_is_optional_and_only_valid_for_simulation():
    assert transport.decode_state(transport.encode_state(SAMPLE)) == SAMPLE
    assert "controls" not in json.loads(transport.encode_state(replace(SAMPLE, controls=None)))
    hardware = replace(SAMPLE, qpos=None, qvel=None)
    invalid = transport.decode_state(transport.encode_state(hardware))
    assert invalid.controls is None
    assert InputStatus(transport.UNREADABLE, False) in invalid.inputs


@pytest.mark.parametrize("bad", [
    None, {}, [None], [KEYS, KEYS], [KEYS, TOUCH, PAD, KEYS],
    [{"type": "reset"}], [{"type": "play", "playing": False}],
    [{"type": "parameter", "name": "gain", "value": 1}],
    [{"type": "drag", "bodyID": 0, "force": [0] * 3, "point": [0] * 3}],
    [{"type": "place", "bodyID": 0, "offset": [0] * 3}],
    [{**KEYS, "pressed": [1]}], [{**KEYS, "pressed": ["KeyX"] * 65}],
    [{**PAD, "pads": [{"id": "invalid"}]}], [{**TOUCH, "active": 1}],
    [KEYS, {**TOUCH, "reset": True}],
])
def test_non_input_commands_and_malformed_snapshots_are_rejected_as_a_whole(bad):
    doc = json.loads(transport.encode_state(SAMPLE))
    invalid = transport.decode_state(json.dumps({**doc, "controls": bad}))
    assert invalid.controls is None
    assert InputStatus(transport.UNREADABLE, False) in invalid.inputs


@pytest.fixture
def arm(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    source = ARM_CONTROLLER.replace("constant, project", "concat, project").replace(
        "physics_hz=200)", 'physics_hz=200, parameters={{"forward": {{"default": 0, "range": [-1, 1]}}}})'
    ).replace(
        "target=constant({target!r}).action()",
        'control=concat([robot.commands(keyboard={{"mappings": [{{"key": "KeyX", "value": 1}}]}}, '
        'gamepad={{"mappings": [{{"button": "A", "value": 2}}]}}), robot.commands("forward", 0, 0).at(0)]).action()',
    )
    with closing(CompiledProject(write_arm_project(tmp_path / "arm", controller=source))) as project:
        project.prepare()
        project.reset()
        yield project, SimAdapter(project.physics.model, project.physics.data).snapshot()


def test_keyboard_and_gamepad_use_the_project_mapping_for_one_sample(arm):
    from botlab._runtime import _command_input

    project, sample = arm
    for controls, code in (((KEYS,), 1), (None, 0), ((PAD,), 2), ((), 0)):
        state = transport.decode_state(transport.encode_state(replace(sample, controls=controls)))
        assert project.compute(state, simulation=True).control[0] == code
        assert not _command_input.pressed_keys() and not _command_input.gamepads()
    assert project.compute(sample, simulation=True, commands={"commands": [2]}).control[0] == 2
    project.compute(sample, simulation=True, commands={"commands": None})


def test_direct_states_cannot_control_hardware_or_dispatch_other_commands(arm):
    project, sample = arm
    with pytest.raises(AdapterError, match="require a simulation state"):
        project.compute(replace(sample, qpos=None, qvel=None, sim_data=None, controls=(KEYS,)), simulation=False)
    with pytest.raises(AdapterError, match="invalid simulation controls"):
        project.compute(replace(sample, controls=(KEYS, {"type": "reset"})), simulation=True)
    assert project.compute(sample, simulation=True).control[0] == 0


def test_touch_uses_the_project_axis_and_drops_input_on_release_and_reset(arm):
    project, sample = arm
    held = replace(sample, controls=(TOUCH,))
    released = replace(sample, controls=({**TOUCH, "pressed": []},))
    assert project.compute(held, simulation=True).control[1] == 1
    assert project.compute(released, simulation=True).control[1] == 0
    project.compute(held, simulation=True)
    project.reset()
    assert project.compute(sample, simulation=True).control[1] == 0


def test_inputs_are_released_even_if_a_reader_fails(arm, monkeypatch):
    from botlab._runtime import _command_input

    project, sample = arm

    def failed_reader(*args):
        assert _command_input.pressed_keys() == {"KeyX"}
        assert _command_input.gamepads() == tuple(PAD["pads"])
        assert _command_input._INPUT["touch_buttons"] == {"accelerator"}
        raise RuntimeError("reader failed")

    monkeypatch.setattr(project.observations, "_fill_bindings", failed_reader)
    with pytest.raises(RuntimeError, match="reader failed"):
        project.compute(replace(sample, controls=SAMPLE.controls), simulation=True)
    assert not _command_input.pressed_keys() and not _command_input.gamepads()
    assert not _command_input._INPUT["touch_enabled"]
    assert not _command_input._INPUT["touch_buttons"]
