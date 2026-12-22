"""One graph step over independent robot slices and a shared scene snapshot."""

import struct
from contextlib import closing
from dataclasses import replace

import pytest

from omo import transport
from omo.botlab_project import CompiledProject, ProjectNotSupported
from omo.contract import BOTLAB
from omo.sim import SimAdapter
from tests.omo.conftest import browser_info, browser_state
from tests.omo.test_robot_scope import _project

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")

CONTROLLER = '''
from botlab import PolicyController, Robot, compute, project

project("Pair", control_hz=50, physics_hz=200,
        parameters={"bias": {"default": 0.25, "range": [-1, 1]}})

def pendulum(name, x, z):
    return Robot("robot.xml", name=name, config={
        "actionDimension": 1, "jointQposOffset": 7, "jointQvelOffset": 6,
        "defaultJointPositions": [0.0], "actionScale": 1.0,
        "spawnPosition": [x, 0.0, z],
    })

first = pendulum("first", 0., 2.)
second = pendulum("second", 1., 3.)

def create_controller(sim):
    tick = 0

    async def sample(values, frame):
        nonlocal tick
        tick += 1
        sim.emit_scene({"tick": tick, "frame": frame.index, "x": values["state"][0]})
        return {"x": [values["state"][0]]}

    def restart():
        nonlocal tick
        tick = 0

    shared = compute("shared", inputs={"state": second.body_position("base")},
                     outputs={"x": 1}, run=sample, reset=restart)

    def controller(robot, mode):
        base = robot.base_height() + robot.qpos([0]) + robot.base_linear_velocity().at(0)
        state = base + robot.joint_position(order="native") + robot.last_action() + robot.commands("bias")
        action = (state + shared["x"] + second.qvel([0])).action()
        metrics = {robot.id + "_height": robot.base_height()}
        if mode == "pd":
            return PolicyController(robot, target=action, kp=5., kd=1., effort_limit=10., metrics=metrics)
        return PolicyController(robot, control=action, metrics=metrics)

    return [controller(second, "SECOND_MODE"), controller(first, "FIRST_MODE")]
'''


def _pair(tmp_path, first, second):
    controller = CONTROLLER.replace("FIRST_MODE", first).replace("SECOND_MODE", second)
    return _project(tmp_path, controller)


def _sim(project):
    sim = SimAdapter(project.physics.model, project.physics.data)
    project.prepare(browser_info(sim.model))
    project.reset(reset_physics=False)
    return sim


@pytest.mark.parametrize("mode", ["raw", "pd"])
def test_group_hil_uses_one_snapshot_and_scoped_actions(tmp_path, mode):
    with closing(CompiledProject(_pair(tmp_path, mode, mode))) as project:
        assert not project.has_unsent_scene_events
        sim = _sim(project)
        sub = project.web_subscription()
        assert transport.decode_web_reset(transport.encode_reset(1, project=sub)) == (1, sub)
        assert sub["robot"] == {"nq": 16, "nv": 14}
        assert [plan["owner"] for plan in sub["plans"]] == ["second", "first"]
        assert len({plan["nodes"][0]["id"] for plan in sub["plans"]}) == 2
        sensor, = sub["sensors"]
        assert sensor["data"]["robot"] == "second"
        assert sensor["data"]["namePrefix"]
        # Distinct velocities and one shared web-only sample prove we read the
        # browser snapshot, not the unstepped local robot model.
        state = browser_state(sim.snapshot())
        qvel = list(state.qvel)
        qvel[0], qvel[7] = 0.25, 0.5
        sample = replace(state, qvel=tuple(qvel), parameters={"bias": 0.5},
                         sensors={sensor["id"]: (struct.pack("<3f", 2., 0., 3.),)})
        with pytest.raises(ProjectNotSupported, match="require simulation"):
            project.compute(sample, simulation=False)
        result = project.compute(sample, simulation=True)
        assert project.has_unsent_scene_events
        frame = project.output.frame(sample, result, session="pair", sequence=0, validity_s=0.02)
        if mode == "pd":
            assert frame.mode == BOTLAB and frame.output["substepPd"]["ctrlIndices"] == [1, 0]
            assert result.control is None
            assert list(result.substep_pd["target"]) == [7.5, 5.25]
            assert list(result.substep_pd["ctrl_indices"]) == [1, 0]
            assert list(result.substep_pd["qpos_indices"]) == [15, 7]
            assert list(result.substep_pd["qvel_indices"]) == [13, 6]
        else:
            assert frame.mode == BOTLAB and frame.output["ctrl"] == [5.25, 7.5]
            assert result.substep_pd is None and list(result.control) == [5.25, 7.5]
        assert project.telemetry() == {
            "metrics": {"first_height": 2., "second_height": 3.},
            "readback": {"bias": 0.5}, "inference_ms": 0., "calls": 0,
            "sceneEvents": [{"tick": 1, "frame": 0, "x": 2.}],
        }
        assert "sceneEvents" not in project.telemetry()
        assert not project.has_unsent_scene_events
        # Each controller sees only its own last action. The shared async
        # computation emits one event, even with two independent consumers.
        project.compute(replace(sample, parameters={"bias": 0.}), simulation=True)
        assert project.action["first"].tolist() == [10.]
        assert project.action["second"].tolist() == [14.5]
        assert project.telemetry()["sceneEvents"] == [{"tick": 2, "frame": 1, "x": 2.}]
        project.reset(reset_physics=False)
        assert not project._events_sent
        assert not project.has_unsent_scene_events
        assert "sceneEvents" not in project.telemetry()
        assert project.action is None
        project.compute(sample, simulation=True)
        assert project.action["second"].tolist() == [7.5]
        assert project.has_unsent_scene_events
        assert project.telemetry()["sceneEvents"] == [{"tick": 1, "frame": 0, "x": 2.}]
        assert not project.has_unsent_scene_events


def test_group_local_and_hil_match_on_the_same_inputs(tmp_path):
    from botlab import open_headless

    path = _pair(tmp_path, "raw", "raw")
    with open_headless(path) as native:
        native.session.register_scene_event_receiver(lambda event: None)
        first = native.step()
        assert first.control.tolist() == [3.25, 5.25]
        native.reset()
        assert native.step().control.tolist() == first.control.tolist()
    with closing(CompiledProject(path)) as project:
        project.prepare()
        project.reset()
        sim = SimAdapter(project.physics.model, project.physics.data)
        sample = sim.snapshot(fields=project.observations.sim_fields)
        assert project.compute(sample, simulation=True).control == first.control.tolist()


def test_group_combines_raw_and_substep_pd_in_one_browser_step(tmp_path):
    with closing(CompiledProject(_pair(tmp_path, "raw", "pd"))) as project:
        sim = _sim(project)
        sensor, = project.web_subscription()["sensors"]
        state = replace(browser_state(sim.snapshot()), parameters={"bias": 0.25},
                        sensors={sensor["id"]: (struct.pack("<3f", 1., 0., 3.),)})
        result = project.compute(state, simulation=True)
        frame = project.output.frame(state, result, session="pair", sequence=1, validity_s=.04)
        assert frame.targets == ()
        assert frame.output["ctrl"] == list(result.control)
        assert frame.output["substepPd"]["ctrlIndices"] == [1]
        assert list(result.substep_pd["target"]) == frame.output["substepPd"]["target"]
        assert transport.decode_frame(transport.encode_frame(frame)) == frame


def test_foreign_last_action_in_a_compiled_group_is_rejected(tmp_path):
    source = CONTROLLER.replace(
        'return [controller(second, "SECOND_MODE"), controller(first, "FIRST_MODE")]',
        '''controllers = [controller(second, "raw"), controller(first, "raw")]
    # A hand-written plan must not bypass the SDK's ownership check.
    for node in controllers[0]._plan_data["nodes"]:
        if node["type"] == "obs-actions":
            node["data"]["robot"] = "first"
    return controllers''',
    )
    with pytest.raises(RuntimeError, match="obs-actions may only read its own robot"):
        CompiledProject(_project(tmp_path, source))


def test_single_plan_foreign_robot_reference_reads_its_own_scope(tmp_path):
    """A single plan's explicit robot reference is scoped by bp's robot_scope,
    not read at the origin robot's offset zero."""
    source = CONTROLLER.replace(
        'return [controller(second, "SECOND_MODE"), controller(first, "FIRST_MODE")]',
        'return controller(first, "raw")',
    )
    path = _project(tmp_path, source)
    with closing(CompiledProject(path)) as project:
        qvel_bindings = [b for b in project.session.observation_bindings()
                         if b["type"] == "obs-qvel" and b["data"].get("robot") == "second"]
        assert qvel_bindings and qvel_bindings[0]["qvelOffset"] == 7
        sim = _sim(project)
        state = browser_state(sim.snapshot())
        qpos, qvel = list(state.qpos), list(state.qvel)
        qvel[0], qvel[7] = 0.5, 0.25
        sensor, = project.web_subscription()["sensors"]
        state = replace(state, qpos=tuple(qpos), qvel=tuple(qvel), parameters={"bias": 0.0},
                        sensors={sensor["id"]: (struct.pack("<3f", 1., 0., 3.),)})
        result = project.compute(state, simulation=True)
        # base_height(2) + qpos[0](0) + base_lin_vel.x(qvel[0]=0.5)
        # + joint_pos(0) + last_action(0) + bias(0) + shared x (second base x = 1.0)
        # + second.qvel([0]) at qvel[7] (0.25) = 3.75; reading qvel[0] would give 4.0.
        assert list(result.control) == [3.75]


def test_custom_group_hil_reads_one_scene_and_the_correct_robot_slice(tmp_path):
    source = CONTROLLER.split("def create_controller")[0] + '''
from botlab import Controller

class Probe(Controller):
    def step(self, observation, frame):
        assert self.robot.observe() == observation
        assert observation["scene_qpos"] == observation["qpos"]
        assert observation["scene_qvel"] == observation["qvel"]
        assert len(observation["scene_qpos"]) == 16
        assert len(observation["scene_qvel"]) == 14
        assert observation["qpos"][0] == 0.5 and observation["qvel"][0] == 0.25
        assert observation["robot_qpos"][:3] == observation["base_position"]
        assert observation["robot_qvel"][:6] == observation["base_velocity"]
        return [observation["robot_qpos"][0] + observation["robot_qvel"][0]]

def create_controller(sim):
    return [Probe(second), Probe(first)]
'''
    with closing(CompiledProject(_project(tmp_path, source))) as project:
        sim = _sim(project)
        sample = browser_state(sim.snapshot(fields=project.observations.sim_fields))
        # Override the local data on the wire to prove both scopes use the same web frame.
        pos, vel = list(sample.qpos), list(sample.qvel)
        pos[0], pos[8] = 0.5, 1.25
        vel[0], vel[7] = 0.25, 0.5
        state = replace(sample, qpos=tuple(pos), qvel=tuple(vel), parameters={"bias": 0.25})
        result = project.compute(state, simulation=True)
        assert list(result.control) == [0.75, 1.75]
