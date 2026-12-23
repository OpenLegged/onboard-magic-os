"""A robot preset governs the controller, HIL wire and simulated command receiver."""

from contextlib import closing
from dataclasses import replace
from shutil import copytree

import numpy as np
import pytest
import yaml

from omo._errors import AdapterError
from omo.adapter import load_manifest
from omo.botlab_project import CompiledProject
from omo.bus import MemoryBus
from omo.contract import EFFORT, Effort
from omo.host import FAULT, ControlHost
from omo.replay import ReplayController
from omo.sim import SimAdapter
from omo.sim.node import SimNode
from omo.torque_speed import load_simulation_limits
from tests.omo.conftest import EXAMPLE, browser_info, browser_state, control, pd
from tests.omo.test_robot_scope import NATIVE_GROUP_CONTROLLER, _project

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")

CURVE = {"max_effort": 0.5, "rated_speed": 2, "no_load_speed": 6}


def arm(tmp_path, *, raw=False, **limits):
    path = copytree(EXAMPLE, tmp_path / "arm")
    preset = path / "arm.preset.yaml"
    config = yaml.safe_load(preset.read_text())
    config["limits"].update(limits)
    preset.write_text(yaml.safe_dump(config))
    if raw:
        source = path / "controller.py"
        source.write_text(source.read_text().replace("target=", "control="))
    return path


def frame(project, state, result):
    return project.output.frame(state, result, session="policy", sequence=1, validity_s=.04)


@pytest.mark.parametrize(("limits", "error"), [
    ({"position": [-.5, .5]}, "joint0.*q_des"),
    ({"velocity": [1, 2]}, "joint0.*dq_des"),
])
def test_out_of_range_graph_is_rejected_before_physics_or_dispatch(tmp_path, limits, error):
    path = arm(tmp_path, **limits)
    with ControlHost(path) as host:
        host.start()
        report = host.tick()
        assert host.state == FAULT and host.adapter.time == 0 and host.accepted == 0
        assert report.ended == host.reason
    for profile in (None, load_manifest(path)):
        with ReplayController(path, manifest=profile) as replay:
            physics = replay.project.physics
            sample = SimAdapter(physics.model, physics.data).state()
            with pytest.raises(AdapterError, match=error) as exc:
                replay.compute(sample)
            assert str(exc.value) == report.ended
    with closing(CompiledProject(path)) as project:
        physics = project.physics
        project.prepare(browser_info(physics.model))
        state = browser_state(SimAdapter(physics.model, physics.data).snapshot())
        with pytest.raises(AdapterError, match=error) as exc:
            frame(project, state, project.compute(state, simulation=True))
        assert str(exc.value) == report.ended


@pytest.mark.parametrize(("column", "value", "error"), [
    ("kps", 26, "kp"), ("kds", 1.01, "kd"), ("effort_min", -5.1, "effort range"),
    ("effort_max", 5.1, "effort range"), ("target", 2.1, "q_des"),
])
@pytest.mark.parametrize("web", [False, True])
def test_check_dynamic_pd_columns_on_every_step(tmp_path, column, value, error, web):
    with closing(CompiledProject(arm(tmp_path))) as project:
        physics = project.physics
        project.prepare(browser_info(physics.model) if web else None)
        sample = SimAdapter(physics.model, physics.data).snapshot()
        state = browser_state(sample) if web else sample
        result = project.compute(state, simulation=True)
        frame(project, state, result)
        result.substep_pd[column][0] = value
        with pytest.raises(AdapterError, match="joint0.*" + error):
            frame(project, state, result)


@pytest.mark.parametrize("raw", [False, True])
@pytest.mark.parametrize("web", [False, True])
def test_slew_uses_policy_time_and_reset_forgets_last_target(tmp_path, raw, web):
    path = arm(tmp_path, raw=raw, slew={"joint0": 2, "joint1": 10})
    with closing(CompiledProject(path)) as project:
        physics = project.physics
        project.prepare(browser_info(physics.model) if web else None)
        sample = SimAdapter(physics.model, physics.data).snapshot()
        sample = browser_state(sample) if web else sample
        result = project.compute(sample, simulation=True)
        vector = result.control if raw else result.substep_pd["target"]
        vector[0] = 0.
        frame(project, sample, result)
        vector[0] = .0625
        with pytest.raises(AdapterError, match=r"joint0.*slew"):
            frame(project, replace(sample, stamp=.02), result)
        frame(project, replace(sample, stamp=.03125), result)
        project.reset()
        vector[0] = -.75
        frame(project, sample, result)


@pytest.mark.parametrize("raw", [False, True])
def test_receiver_retransmission_does_not_restart_slew_and_rejection_is_atomic(tmp_path, raw):
    with closing(CompiledProject(arm(tmp_path, slew=2))) as project:
        adapter = SimNode(MemoryBus(), project).adapter

        def request(seq, first, second):
            make = Effort if raw else pd
            targets = (("joint0", make(first)), ("joint1", make(second)))
            return control(seq, targets, mode=EFFORT) if raw else control(seq, targets)

        assert adapter.command(request(1, 0., 0.)).accepted
        adapter.advance()
        assert adapter.command(request(2, 0., 0.)).accepted
        adapter.advance()
        bad = adapter.command(request(3, .08, 1.))
        assert not bad.accepted and "joint1" in bad.reason and "slew" in bad.reason
        assert adapter.command(request(3, -.08, .08)).accepted
        adapter.reset()
        assert adapter.command(replace(request(1, 1., 1.), generation=2)).accepted


def test_receiver_checks_desired_velocity_not_measured_velocity(tmp_path):
    with closing(CompiledProject(arm(tmp_path, velocity=[-1, 1]))) as project:
        adapter = SimNode(MemoryBus(), project).adapter
        adapter.data.qvel[0] = 10
        receipt = adapter.command(control(targets=(("joint0", pd(dq_des=2)), ("joint1", pd()))))
        assert not receipt.accepted and "dq_des" in receipt.reason
        assert adapter.command(control()).accepted


def test_velocity_controller_checks_reference_before_reducing_to_direct_torque(tmp_path):
    path = arm(tmp_path, raw=True, velocity=[-1, 1])
    source = path / "controller.py"
    action = "constant([0.9, -1.4]).action()"
    source.write_text(source.read_text().replace(action, f"robot.velocity_pd({action})"))
    with ControlHost(path) as host:
        host.start()
        report = host.tick()
        assert host.state == FAULT and host.adapter.time == 0
        assert "joint1" in report.ended and "limits.velocity" in report.ended


def test_browser_mixed_action_uses_mapped_pd_and_checks_only_remaining_raw_slots(tmp_path):
    with closing(CompiledProject(arm(tmp_path))) as project:
        physics = project.physics
        project.prepare(browser_info(physics.model))
        sample = browser_state(SimAdapter(physics.model, physics.data).snapshot())
        result = project.compute(sample, simulation=True)
        # The ignored ctrl slot for joint1 must not defeat the valid PD row.
        part = {key: value[1:].copy() for key, value in result.substep_pd.items()}
        mixed = replace(result, control=np.array([4., 99.]), substep_pd=part)
        assert frame(project, sample, mixed).output["substepPd"]["ctrlIndices"] == [1]
        mixed.control[0] = 6.
        with pytest.raises(AdapterError, match="joint0.*tau"):
            frame(project, sample, mixed)
        mixed.control[0] = 4.
        part["qvel_indices"][0] = 0
        with pytest.raises(AdapterError, match="joint1.*wrong model indices"):
            frame(project, sample, mixed)


def test_curve_uses_measured_speed_and_recovers_held_torque(tmp_path):
    curves = {"joint1": dict(CURVE, max_effort=1), "joint0": CURVE}
    with closing(CompiledProject(arm(tmp_path, torqueSpeed=curves))) as project:
        assert list(project.torque_speed) == ["joint0", "joint1"]
        adapter = SimNode(MemoryBus(), project).adapter
        assert adapter.command(control(mode=EFFORT)).accepted
        for speed, expected in ((6, 0.), (4, .25), (0, .5)):
            adapter.data.qvel[:2] = speed
            adapter._substep()
            assert adapter.data.ctrl == pytest.approx([expected, -1.])


def test_one_robot_can_have_limits_without_affecting_another(tmp_path):
    source = NATIVE_GROUP_CONTROLLER.replace(
        '"spawnPosition":',
        f'"jointNames": ["hinge"], "limits": {{"effort": [-2, 2], "torqueSpeed": {{"hinge": {CURVE}}}}}, '
        '"spawnPosition":',
    )
    with closing(CompiledProject(_project(tmp_path, source))) as project:
        adapter = SimNode(MemoryBus(), project).adapter
        first, second = adapter.joints
        assert list(project.torque_speed) == [second]
        assert adapter.limits[first].effort.high == 10 and adapter.limits[second].effort.high == 2
        targets = ((first, Effort(3.)), (second, Effort(1.)))
        assert adapter.command(control(mode=EFFORT, targets=targets)).accepted
        adapter._substep()  # the first substep starts at rest
        assert adapter.data.ctrl == pytest.approx([3., .5])


def test_measured_direct_effort_replay_derates_only_after_rejecting_illegal_requests(tmp_path):
    path = arm(tmp_path, raw=True, torqueSpeed={"joint0": dict(CURVE), "joint1": dict(CURVE)})
    profile = path / "config/sim2real.yaml"
    doc = yaml.safe_load(profile.read_text())
    doc["io"]["outputs"]["motors"].update(fields={"name": "name", "effort": "effort"}, units={"effort": "Nm"})
    profile.write_text(yaml.safe_dump(doc))
    with ReplayController(path, manifest=load_manifest(path)) as replay:
        physics = replay.project.physics
        physics.data.qvel[:] = 4
        sample = SimAdapter(physics.model, physics.data).state()
        assert [target.tau for _, target in replay.compute(sample).targets] == [.25, -.5]
    controller = path / "controller.py"
    controller.write_text(controller.read_text().replace("[0.9, -1.4]", "[6, -1.4]"))
    with ReplayController(path, manifest=load_manifest(path)) as replay:
        with pytest.raises(AdapterError, match="joint0.*tau"):
            replay.compute(sample)


@pytest.mark.parametrize("measured", [False, True])
def test_replay_checks_elapsed_time_between_recorded_targets(tmp_path, measured):
    path = arm(tmp_path, slew=2)
    source = path / "controller.py"
    source.write_text(source.read_text().replace("constant([0.9, -1.4])", "robot.joint_position()"))
    with ReplayController(path, manifest=load_manifest(path) if measured else None) as replay:
        physics = replay.project.physics
        adapter = SimAdapter(physics.model, physics.data)
        sample = adapter.state if measured else adapter.snapshot
        replay.compute(sample())
        physics.data.qpos[1] = .0625
        next_state = replace(sample(), stamp=.02, sequence=1)
        with pytest.raises(AdapterError, match="joint1.*slew"):
            replay.compute(next_state)
        replay.reset()
        assert dict(replay.compute(next_state).targets)["joint1"].q_des == .0625


def test_runtime_range_override_reaches_native_physics_and_keeps_other_checks(tmp_path):
    path = arm(tmp_path, position=[-.1, .1])
    runtime = path / "config/runtime.yaml"
    runtime.write_text(runtime.read_text() + "\nlimit_pd_target_to_joint_range: false\n")
    with closing(CompiledProject(path)) as project:
        project.session.step_native(0)
        assert project.physics.data.time == pytest.approx(.02)
        with pytest.raises(ValueError, match="effort"):
            project.physics.step_substeps(1, ctrl=[6, 0])


def test_preset_is_rechecked_after_device_manifest_was_loaded(tmp_path):
    path = arm(tmp_path, slew=2)
    manifest = load_manifest(path)
    file = path / "arm.preset.yaml"
    config = yaml.safe_load(file.read_text())
    config["limits"]["slew"] = 3
    file.write_text(yaml.safe_dump(config))
    with pytest.raises(AdapterError, match="limits.slew"):
        ReplayController(path, manifest=manifest)


def test_invalid_nested_curve_fails_at_the_adapter_boundary():
    config = {"jointNames": ["hinge"], "actionDimension": 1,
              "limits": {"torqueSpeed": {"hinge": dict(CURVE, rated_speed=6)}}}
    with pytest.raises(AdapterError, match=r"limits.torqueSpeed.hinge"):
        load_simulation_limits(None, {"": config})
