"""Only raw input snapshots can reach a simulated project's command nodes."""

import json
from contextlib import closing
from dataclasses import replace

import pytest

from omo import transport
from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.contract import IDLE, InputStatus, JointSample, RobotState
from omo.sim import SimAdapter
from tests.omo.conftest import ARM_CONTROLLER, MAIN, write_arm_project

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


RAMP_XML = """<mujoco>
  <option gravity="0 0 -9.81"/>
  <worldbody><body name="root" pos="0 0 1">
    <geom type="sphere" size="0.05" mass="1"/>
    <body pos="0 0 -0.2"><joint name="joint0" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
      <body pos="0 0 -0.2"><joint name="joint1" axis="1 0 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
        <body pos="0 0 -0.2"><joint name="joint2" axis="0 0 1"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
        </body>
      </body>
    </body>
  </body></worldbody>
  <actuator>
    <motor joint="joint0"/><motor joint="joint1"/><motor joint="joint2"/>
  </actuator>
</mujoco>
"""

RAMP_CONFIG = dict(
    actionDimension=3, jointQposOffset=0, jointQvelOffset=0,
    policyJointOrder=[0, 1, 2], motorJointOrder=[0, 1, 2],
    defaultJointPositions=[0, 0, 0], actionScale=1,
    kp=[10, 20, 30], kd=[0.5, 0.8, 1.0], effortLimit=[5, 7, 9],
)

RAMP_CONTROLLER = '''from botlab import Robot, PolicyController, project

project("OMO ramp", control_hz=50, physics_hz=200,
        parameters=dict(forward=dict(default=0.0, range=[-1.0, 1.0]),
                        lateral=dict(default=0.0, range=[-1.0, 1.0]),
                        yaw=dict(default=0.0, range=[-1.0, 1.0])))
robot = Robot("robot.xml", config={config!r})


def create_controller(sim):
    commands = robot.commands(
        "forward", "lateral", "yaw",
        keyboard=dict(bindings=dict(forward=dict(increase="KeyW", decrease="KeyS"))),
        gamepad=dict(bindings=dict(forward=dict(stick="L", axis=0, invert=False))),
        ramp_rate=1.0,
    )
    return PolicyController(robot, control=commands.action())
'''


def _write_ramp_project(directory):
    directory.mkdir(parents=True)
    (directory / "robot.xml").write_text(RAMP_XML, encoding="utf-8")
    (directory / "controller.py").write_text(
        RAMP_CONTROLLER.format(config=RAMP_CONFIG), encoding="utf-8"
    )
    (directory / "main.py").write_text(MAIN, encoding="utf-8")
    return directory


HELD_STICK = {"type": "gamepad", "pads": [{
    "id": "controller", "index": 0, "connected": True, "axes": [1.0, 0.0, 0.0, 0.0],
    "buttons": [{"pressed": False, "value": 0.0} for _ in range(17)],
}]}


def test_interactive_ramps_use_the_state_clock_and_reset_clears_them(tmp_path, monkeypatch):
    pytest.importorskip("mujoco")
    monkeypatch.setattr("time.monotonic", lambda: 1000.0)
    monkeypatch.setattr("time.time", lambda: 2000.0)
    directory = _write_ramp_project(tmp_path / "ramp")
    with closing(CompiledProject(directory)) as project:
        project.prepare()
        project.reset()
        base = SimAdapter(project.physics.model, project.physics.data).snapshot()
        for controls in (({"type": "keys", "pressed": ["KeyW"]},), (HELD_STICK,)):
            first = project.compute(replace(base, stamp=1.0, controls=controls), simulation=True)
            assert list(first.control) == [0.0, 0.0, 0.0]
            second = project.compute(replace(base, stamp=1.25, controls=controls), simulation=True)
            assert list(second.control) == pytest.approx([0.25, 0.0, 0.0])
            project.reset(reset_physics=False)
            restarted = project.compute(replace(base, stamp=1.5, controls=controls), simulation=True)
            assert list(restarted.control) == [0.0, 0.0, 0.0]
            later = project.compute(replace(base, stamp=1.75, controls=controls), simulation=True)
            assert list(later.control) == pytest.approx([0.25, 0.0, 0.0])
            project.reset(reset_physics=False)


def test_measured_commands_use_the_state_clock_for_ramps(tmp_path):
    pytest.importorskip("mujoco")
    from botlab._runtime import _command_input

    directory = _write_ramp_project(tmp_path / "ramp")
    with closing(CompiledProject(directory)) as project:
        project.prepare()
        project.reset()
        names = tuple(project.observations._joint_names)
        joints = tuple(JointSample(name, 0.0, 0.0, 0.0) for name in names)
        assert names == tuple(project.observations.layout.actuation)
        state = RobotState("arm", 1, 0, 1.0, IDLE, joints,
                           (InputStatus("joint_state", True),),
                           qpos=None, qvel=None)
        previous = _command_input.set_input_snapshot(())
        _command_input.set_pressed_keys(("KeyW",))
        try:
            first = project.compute(state, simulation=False)
            assert list(first.control) == [0.0, 0.0, 0.0]
            second = project.compute(replace(state, stamp=1.25), simulation=False)
            assert list(second.control) == pytest.approx([0.25, 0.0, 0.0])
            project.reset(reset_physics=False)
            restarted = project.compute(replace(state, stamp=2.0), simulation=False)
            assert list(restarted.control) == [0.0, 0.0, 0.0]
        finally:
            _command_input.restore_input_snapshot(previous)
            _command_input.reset_input_state()
            _command_input.release_all_command_nodes()
