"""Numerical reference: feed native state sequences to the offline graph."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from omo._errors import AdapterError
from omo.botlab_project import ProjectNotSupported
from omo.contract import EFFORT, ImuSample, InputStatus
from omo.host import NOT_READY, ControlHost
from omo.replay import ReplayController
from omo.sim import SimAdapter
from tests.omo.conftest import ARM_CONTROLLER, write_arm_project

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


def controller(signal, *, raw=False):
    source = ARM_CONTROLLER.replace("import Robot", "import Model, concat, Robot")
    source = source.replace("constant({target!r}).action()", f"({signal}).action()")
    return source.replace("target=", "control=") if raw else source


def observations(bindings):
    return {b["nodeId"]: b["processor"].output_buffers[0].copy() for b in bindings}


def measured(replay):
    physics = replay.project.physics
    return SimAdapter(physics.model, physics.data).state()


@pytest.mark.parametrize("floating", [False, True])
def test_replay_matches_native_observations_onnx_and_pd_without_stepping(tmp_path, floating):
    from botlab import open_headless

    # A real 1x1 ONNX inference. On a floating robot the second axis also
    # depends on the current base orientation, not just on actuated joints.
    second = "robot.projected_gravity().at(0)" if floating else "robot.joint_position().at(1)"
    source = controller(
        f'concat([Model("negate.onnx")(robot.joint_position().at(0)), {second}]) + constant({{target!r}})'
    )
    path = write_arm_project(tmp_path / "arm", floating=floating, controller=source)
    asset = Path(__file__).parents[1] / "assets" / "negate.onnx"
    (path / asset.name).write_bytes(asset.read_bytes())
    records = []
    with open_headless(path) as native:
        sim = SimAdapter(native.physics.model, native.physics.data)
        for sequence in range(20):
            state = replace(sim.snapshot(), sequence=sequence)
            step = native.step()
            inputs = observations(native.session._executor.observation_bindings)
            records.append((state, inputs, step.action.copy(), step.substep_pd["target"].copy()))
    assert not np.array_equal(records[0][2], records[-1][2])

    with ReplayController(path) as replay:
        assert replay.control_hz == 50
        for _ in range(2):
            replay.reset()
            initial = replay.project.physics.data.qpos.copy()
            for state, inputs, action, target in records:
                frame = replay.compute(state, dt=0.02)
                actual = replay.project.observations.values()
                assert actual.keys() == inputs.keys()
                for name, values in inputs.items():
                    np.testing.assert_array_equal(actual[name], values)
                np.testing.assert_array_equal(replay.project.action, action)
                np.testing.assert_array_equal([t.q_des for _, t in frame.targets], target)
                assert frame.sequence == state.sequence + 1
            assert replay.project.physics.data.time == 0.0
            np.testing.assert_array_equal(replay.project.physics.data.qpos, initial)


def test_measured_imu_is_required_and_supplies_the_graph(tmp_path):
    source = controller("concat([robot.base_angular_velocity().at(1), robot.projected_gravity().at(2)])")
    path = write_arm_project(tmp_path / "arm", floating=True, controller=source)
    with ReplayController(path) as replay:
        state = measured(replay)
        with pytest.raises(AdapterError, match="requires a measured IMU"):
            replay.compute(state)
        imu = ImuSample((0, 1, 0, 0), (0.2, -0.25, 0.5), (0, 0, 9.81))
        state = replace(state, imu=imu, inputs=(*state.inputs, InputStatus("imu", True)))
        with pytest.raises(AdapterError, match="invalid IMU"):
            replay.compute(replace(state, imu=replace(imu, orientation=(0, 0, 0, 0))))
        frame = replay.compute(state)
        assert [t.q_des for _, t in frame.targets] == [-0.25, 1.0]


def test_measured_gravity_matches_floating_base_at_full_input_precision(tmp_path):
    source = controller("robot.projected_gravity()[[0, 2]]")
    path = write_arm_project(tmp_path / "arm", floating=True, controller=source)
    with ReplayController(path) as replay:
        physics = replay.project.physics
        # Rounding this attitude before or after projection differs on both target axes.
        physics.data.qpos[3:7] = np.arange(1, 5) / np.sqrt(30)
        sim = SimAdapter(physics.model, physics.data)
        snapshot = sim.snapshot()
        imu = ImuSample(snapshot.qpos[3:7], snapshot.qvel[3:6], (0, 0, 9.81))
        sample = replace(sim.state(), imu=imu, inputs=(*snapshot.inputs, InputStatus("imu", True)))
        expected = replay.compute(snapshot)
        inputs = replay.project.observations.values()
        replay.reset()
        actual = replay.compute(sample)
        assert replay.project.observations.values() == inputs
        assert actual.targets == expected.targets


def test_measured_path_does_not_fabricate_base_velocity(tmp_path):
    source = controller("robot.base_linear_velocity()[[0, 1]]")
    path = write_arm_project(tmp_path / "arm", floating=True, controller=source)
    with ReplayController(path) as replay:
        with pytest.raises(AdapterError, match="missing measured observations: obs-base-lin-vel"):
            replay.compute(measured(replay))


def test_measured_replay_skips_only_unavailable_metrics_and_restores_simulation(tmp_path):
    source = controller("q").replace(
        "    return PolicyController(robot, ",
        '    q = robot.joint_position()\n'
        '    z = robot.base_height()\n'
        '    derived = Model("negate.onnx")(z + q.at(0))\n'
        '    return PolicyController(robot, metrics={{"altitude": z, "derived": derived, "joint": q.at(0)}}, ',
    )
    path = write_arm_project(tmp_path / "arm", floating=True, controller=source)
    asset = Path(__file__).parents[1] / "assets" / "negate.onnx"
    (path / asset.name).write_bytes(asset.read_bytes())
    with ReplayController(path) as replay:
        project = replay.project
        sim = SimAdapter(project.physics.model, project.physics.data)
        sample = sim.snapshot()
        state = sim.state()
        height = next(b["nodeId"] for b in project.observations.bindings if b["type"] == "obs-base-height")
        for _ in range(2):
            replay.reset()
            for i, value in enumerate((0.25, 0.5)):
                joints = (replace(state.joints[0], position=value), state.joints[1])
                frame = replay.compute(replace(state, sequence=i, stamp=i * 0.02, joints=joints))
                assert [t.q_des for _, t in frame.targets] == [value, 0.0]
                assert height not in project.observations.values()
                assert project.telemetry()["metrics"] == {"joint": value}
                assert project.telemetry()["calls"] == 0

            replay.reset()
            replay.compute(sample)
            assert project.observations.values()[height] == [1.0]
            assert project.telemetry()["metrics"] == {"altitude": 1.0, "derived": -1.0, "joint": 0.0}
            assert project.telemetry()["calls"] == 1


def test_measured_replay_requires_height_shared_by_policy_and_metrics(tmp_path):
    source = controller("concat([z, constant([0])])").replace(
        "    return PolicyController(robot, ",
        '    z = robot.base_height()\n    return PolicyController(robot, metrics={{"altitude": z}}, ',
    )
    path = write_arm_project(tmp_path / "arm", floating=True, controller=source)
    with ReplayController(path) as replay:
        with pytest.raises(AdapterError, match="missing measured observations: obs-base-height"):
            replay.compute(measured(replay))


def test_optional_imu_metric_uses_the_first_valid_sample(tmp_path):
    source = controller("robot.joint_position()").replace(
        "    return PolicyController(robot, ",
        '    return PolicyController(robot, metrics={{"gyro": robot.base_angular_velocity().at(1)}}, ',
    )
    path = write_arm_project(tmp_path / "arm", floating=True, controller=source)
    with ReplayController(path) as replay:
        state = measured(replay)
        with pytest.raises(AdapterError, match="state timestamp"):
            replay.compute(replace(state, stamp=-1))
        imu = ImuSample((1, 0, 0, 0), (0, 0.25, 0), (0, 0, 9.81))
        replay.compute(replace(state, imu=imu, inputs=(*state.inputs, InputStatus("imu", True))))
        assert replay.project.telemetry()["metrics"] == {"gyro": 0.25}
        replay.reset()
        replay.compute(state)
        assert replay.project.telemetry()["metrics"] == {}


def test_missing_contact_observation_blocks_launch(tmp_path):
    source = controller('concat([robot.mujoco("body.contact", 1, target="root"), constant([0])])')
    with ControlHost(write_arm_project(tmp_path / "arm", controller=source)) as host:
        assert host.state == NOT_READY
        assert "body.contact requires unavailable contact snapshot" in host.reason


def test_measured_path_requires_passive_joint_and_simulation_preserves_it(tmp_path):
    source = controller("robot.qpos([0, 2])")
    path = write_arm_project(tmp_path / "arm", controller=source)
    xml = path / "robot.xml"
    xml.write_text(xml.read_text().replace(
        "</worldbody>", '<body><joint name="passive"/><geom type="sphere" size="0.05"/></body></worldbody>'
    ))
    with ReplayController(path) as replay:
        state = measured(replay)
        with pytest.raises(AdapterError, match="missing measured passive joints: passive"):
            replay.compute(state)
        sample = replace(state, qpos=(0.0, 0.0, 0.75), qvel=(0.0, 0.0, 0.0))
        frame = replay.compute(sample)
        assert [t.q_des for _, t in frame.targets] == [0.0, 0.75]


def test_replay_checks_clock_and_identity_and_coordinate_consistency(tmp_path):
    with ReplayController(write_arm_project(tmp_path / "arm", floating=True)) as replay:
        data = replay.project.physics
        state = SimAdapter(data.model, data.data).snapshot()
        with pytest.raises(ProjectNotSupported, match="requires a step"):
            replay.compute(state, dt=0.1)
        with pytest.raises(AdapterError, match="floating base"):
            replay.compute(replace(state, qpos=(0.0,) * len(state.qpos)))
        with pytest.raises(AdapterError, match="disagrees"):
            replay.compute(replace(state, qvel=(*state.qvel[:-1], 1.0)))
        frame = replay.compute(state)
        with pytest.raises(AdapterError, match="duplicate or stale"):
            replay.compute(state)
        with pytest.raises(AdapterError, match="generation or session"):
            replay.compute(replace(state, generation=2))
        replay.reset()
        assert replay.compute(state).session != frame.session


def test_external_parameters_change_effort_without_pd(tmp_path):
    source = controller('concat([robot.commands("gain"), constant([-0.25])])', raw=True)
    source = source.replace('physics_hz=200)', 'physics_hz=200, parameters={{"gain": {{"default": 1, "range": [0, 2]}}}})')
    with ReplayController(write_arm_project(tmp_path / "arm", controller=source)) as replay:
        state = measured(replay)
        frame = replay.compute(state, parameters={"gain": 0.5})
        assert frame.mode == EFFORT
        assert [target.tau for _, target in frame.targets] == [0.5, -0.25]


def test_discrete_commands_can_be_set_and_released(tmp_path):
    source = controller(
        'concat([robot.commands(keyboard={{"mappings": [{{"key":"KeyX","value":1}}]}}), constant([0])])'
    )
    with ReplayController(write_arm_project(tmp_path / "arm", controller=source)) as replay:
        state = measured(replay)
        first = replay.compute(state, commands={"commands": [1]})
        second = replay.compute(replace(state, sequence=1, stamp=0.02), commands={"commands": None})
        assert first.targets[0][1].q_des == 1.0
        assert second.targets[0][1].q_des == 0.0
