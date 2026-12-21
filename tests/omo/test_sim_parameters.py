"""Declared parameter snapshots are consumed with the matching simulation state."""

import json
import math
from contextlib import closing
from dataclasses import replace

import pytest

from omo import transport
from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.contract import IDLE, InputStatus, RobotState
from omo.sim import SimAdapter
from tests.omo.conftest import browser_info, browser_state, write_arm_project

SAMPLE = RobotState("sim", 1, 0, 0.0, IDLE, (), (InputStatus("joint_state", True),),
                    qpos=(0.0,), qvel=(0.0,))


def test_parameters_are_optional_and_simulation_only():
    assert "parameters" not in json.loads(transport.encode_state(SAMPLE))
    state = replace(SAMPLE, parameters={"gain": 0.25, "mode": 2})
    assert transport.decode_state(transport.encode_state(state)) == state
    measured = replace(state, qpos=None, qvel=None)
    invalid = transport.decode_state(transport.encode_state(measured))
    assert invalid.parameters is None
    assert InputStatus(transport.UNREADABLE, False) in invalid.inputs


def test_unchanged_values_reuse_only_the_current_generation_and_forward_in_full():
    first = replace(SAMPLE, parameters={"gain": 0.0})
    doc = json.loads(transport.encode_state(first))
    unchanged = json.dumps({**doc, "sequence": 1, "stamp": 0.02, "parameters": None})
    current = transport.decode_state(unchanged, previous=first)
    assert current.parameters == {"gain": 0.0}
    assert transport.decode_state(transport.encode_state(current)) == current
    for old in (None, replace(first, generation=0), replace(first, target_id="other")):
        invalid = transport.decode_state(unchanged, previous=old)
        assert invalid.parameters is None
        assert InputStatus(transport.UNREADABLE, False) in invalid.inputs


@pytest.mark.parametrize("bad", [None, [], {"": 1}, {"a": True}, {"a": None}, {"a": "1"},
                                 {"a": 0, "b": [1]}, {"a": 10**400}])
def test_malformed_parameters_fail_the_whole_sample(bad):
    doc = json.loads(transport.encode_state(SAMPLE))
    invalid = transport.decode_state(json.dumps({**doc, "parameters": bad}))
    assert invalid.parameters is None
    assert InputStatus(transport.UNREADABLE, False) in invalid.inputs


@pytest.fixture
def arm(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    source = '''from botlab import Robot, PolicyController, project
project("arm", control_hz=50, physics_hz=200, parameters={{
    "gain": {{"default": 0.25, "range": [-1, 1]}},
    "mode": {{"default": 0, "options": [{{"label":"short","value":0}}, {{"label":"long","value":2}}]}},
}})
robot = Robot("robot.xml", config={config!r})
def create_controller(sim):
    return PolicyController(robot, control=robot.commands("gain", "mode").action(),
        end_after_steps={{"parameter":"mode", "steps":{{0:1, 2:3}}}})
'''
    with closing(CompiledProject(write_arm_project(tmp_path / "arm", controller=source))) as project:
        project.prepare()
        project.reset()
        yield project, SimAdapter(project.physics.model, project.physics.data).snapshot()


def test_web_subscription_matches_declarations(arm):
    project, _ = arm
    subscription = project.web_subscription()
    assert sorted(subscription["parameters"]) == ["gain", "mode"]
    message = transport.encode_reset(1, project=subscription)
    assert transport.decode_web_reset(message) == (1, subscription)
    for invalid in [True, [None], ["gain", "gain"], [""]]:
        bad = transport.encode_reset(1, project={**subscription, "parameters": invalid})
        assert transport.decode_web_reset(bad) is None


def test_web_run_requires_all_declared_parameters_even_on_the_first_step(arm):
    project, sample = arm
    sim = SimAdapter(project.physics.model, project.physics.data)
    project.prepare(browser_info(sim.model))
    sample = browser_state(sample)
    project.reset(reset_physics=False)
    with pytest.raises(AdapterError, match="missing declared browser parameters"):
        project.compute(sample, simulation=True)
    result = project.compute(replace(sample, parameters={"gain": 0.5, "mode": 2}), simulation=True)
    assert result.frame.index == 0 and list(result.control) == [0.5, 2]


def test_initial_parameters_select_duration_and_live_changes_drive_the_graph(arm):
    project, sample = arm
    for index, (gain, mode) in enumerate([(0.5, 2), (0.0, 0), (-0.5, 0)]):
        update = replace(sample, sequence=index, stamp=0.02 * index,
                         parameters={"gain": gain, "mode": mode})
        state = transport.decode_state(transport.encode_state(update))
        result = project.compute(state, simulation=True)
        assert list(result.control) == [gain, mode]
        assert project.telemetry()["readback"] == {"gain": gain, "mode": mode}
        assert result.completed == (index == 2)
    project.reset(reset_physics=False)
    result = project.compute(sample, simulation=True)
    assert result.completed and list(result.control) == [0.25, 0]


def test_rejects_invalid_or_measured_parameters_without_leaking_a_partial_update(arm):
    project, sample = arm
    with pytest.raises(AdapterError, match="require a simulation state"):
        project.compute(replace(sample, parameters={"gain": 1, "mode": 0}), simulation=False)
    for fields in ({"gain": 1}, {"gain": 1, "mode": 2, "other": 1}):
        with pytest.raises(AdapterError, match="declarations"):
            project.compute(replace(sample, parameters=fields), simulation=True)
    for gain, mode, message in [(2, 0, "outside its range"), (1, 1, "option values")]:
        with pytest.raises(RuntimeError, match=message):
            project.compute(replace(sample, parameters={"gain": gain, "mode": mode}), simulation=True)
    assert list(project.compute(sample, simulation=True).control) == [0.25, 0]


def test_a_limit_float32_cannot_hold_is_accepted_and_nothing_past_it(tmp_path):
    np = pytest.importorskip("numpy")
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    source = '''from math import pi
from botlab import Robot, PolicyController, project
project("arm", control_hz=50, physics_hz=200, parameters={{
    "turn": {{"default": 0, "range": [-pi / 2, pi / 2]}},
    "gain": {{"default": 0, "range": [-1, 1]}},
}})
robot = Robot("robot.xml", config={config!r})
def create_controller(sim):
    return PolicyController(robot, control=robot.commands("turn", "gain").action())
'''
    limit = float(np.float32(math.pi / 2))
    assert limit > math.pi / 2
    with closing(CompiledProject(write_arm_project(tmp_path / "arm", controller=source))) as project:
        project.prepare()
        project.reset()
        sample = SimAdapter(project.physics.model, project.physics.data).snapshot()
        for sign in (1, -1):
            project.compute(replace(sample, parameters={"turn": sign * limit, "gain": 0.5}), simulation=True)
            assert list(project.telemetry()["readback"].values()) == pytest.approx([sign * math.pi / 2, 0.5])
        for bad in ({"turn": 1.5708, "gain": 0}, {"turn": 0, "gain": 1.000001}):
            with pytest.raises(RuntimeError, match="outside its range"):
                project.compute(replace(sample, parameters=bad), simulation=True)
