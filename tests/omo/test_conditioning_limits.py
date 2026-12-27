"""Offline conditioning and simulation preset limits for policy frames, HIL wire and physics."""

from __future__ import annotations

import math
from contextlib import closing
from dataclasses import replace
from shutil import copytree

import numpy as np
import pytest
import yaml

from omo._errors import AdapterError
from omo.adapter import load_manifest
from omo.adapter.manifest import Manifest
from omo.botlab_project import CompiledProject
from omo.bus import MemoryBus
from omo.contract import (
    EFFORT,
    IDLE,
    MUJOCO_CTRL,
    Effort,
    ImuSample,
    InputStatus,
    JointSample,
    MujocoCtrl,
    RobotState,
)
from omo.host import FAULT, ControlHost
from omo.real.conditioning import Conditioner, validate_conditioning
from omo.replay import ReplayController
from omo.sim import SimAdapter
from omo.sim.node import SimNode
from omo.torque_speed import TorqueSpeed, load_simulation_limits, parse_torque_speed
from tests.omo.conftest import EXAMPLE, browser_info, browser_state, control, pd, profile_path
from tests.omo.test_robot_scope import NATIVE_GROUP_CONTROLLER, _project

# -- conditioning -----------------------------------------------------


CURVE = {"max_effort": 12, "rated_speed": 2, "no_load_speed": 6}
GUARD = {"reference": "gravity.csv", "threshold_deg": 30, "count_threshold": 1}
TRANSITION = {"duration_s": 0.4, "from": "measured", "nominal_positions": {"joint": 1.0}}
UPRIGHT = (1, 0, 0, 0)
TILTED = (math.sqrt(0.5), 0, math.sqrt(0.5), 0)
HEADER = "frame_id,gx,gy,gz\n"


def manifest(spec=None, path=None):
    doc = {
        "joints": {"canonical_order": ["joint"]},
        "io": {"rates": {"control_hz": 10}},
        "limits": {"position": {"joint": [-1, 1]}},
    }
    if spec is not None:
        doc["conditioning"] = spec
    return Manifest(path, doc, ())


def state(q=0, v=0, orientation=UPRIGHT):
    imu = None if orientation is None else ImuSample(orientation, (0, 0, 0), (0, 0, 0))
    return RobotState("sim", 1, 0, 0.0, IDLE, (JointSample("joint", q, v, 0),), (), imu)


def command(q=0, **fields):
    return control(targets=(("joint", pd(q_des=q, **fields)),))


def position(frame):
    return frame.targets[0][1].q_des


def guarded(tmp_path, rows, count=1):
    profile = manifest({"gravity_guard": {**GUARD, "count_threshold": count}}, profile_path(tmp_path))
    (tmp_path / "gravity.csv").write_text(HEADER + rows, encoding="utf-8")
    return Conditioner(profile)


def test_default_keeps_raw_frame_for_the_existing_static_checks():
    frame = command(2)
    for spec in (None, {"position_policy": "reject"}):
        conditioner = Conditioner(manifest(spec))
        assert conditioner.apply(frame, state()) is frame
        assert conditioner.limit(frame, state()) is frame


@pytest.mark.parametrize(("speed", "direction", "effort"), [
    (0, 1, 12), (2, 1, 12), (4, 1, 6), (6, 1, 0), (8, 1, 0), (8, -1, -12),
    (-2, -1, -12), (-4, -1, -6), (-6, -1, 0), (-8, -1, 0), (-8, 1, 12),
])
def test_speed_curve_limits_only_motoring_and_accounts_for_pd_offset(speed, direction, effort):
    conditioner = Conditioner(manifest({"torque_speed": {"joint": CURVE}}))
    raw = command(direction * 9, kp=10, kd=2, dq_des=0.5, tau_ff=3, tau_min=-16, tau_max=15)
    result = conditioner.apply(raw, state(q=0.25, v=speed))
    assert position(result) == pytest.approx(0.25 + (effort + (speed - 0.5) * 2 - 3) / 10)
    assert result == replace(raw, targets=(("joint", replace(raw.targets[0][1], q_des=position(result))),))


@pytest.mark.parametrize(("fields", "expected"), [({}, 0.6), ({"effort": "tau"}, 0.4)])
def test_speed_projection_only_counts_transmitted_feedforward(fields, expected):
    profile = manifest({"torque_speed": {"joint": CURVE}})
    profile.document["io"]["joint_command"] = {"fields": fields}
    conditioner = Conditioner(profile)
    raw = command(9, kp=10, kd=0, tau_ff=2, tau_min=-16, tau_max=16)
    held = conditioner.apply(raw, state())
    assert position(conditioner.apply(raw, state(v=4))) == pytest.approx(expected)
    assert position(conditioner.limit(held, state(v=4))) == pytest.approx(expected)


def test_measured_anchor_replaces_only_nominal_portion_and_is_captured_once():
    conditioner = Conditioner(manifest({"transition": TRANSITION}))
    # Project already transitions from nominal 1 to 3 in four steps. Measured start is -1.
    first = conditioner.apply(command(1.5), state(q=-1))
    assert position(first) == 0
    assert conditioner.limit(first, state(q=0.8)) == first
    for step in (2, 3, 4, 5):
        alpha = min(1, step / 4)
        actual = conditioner.apply(command(1 + 2 * alpha), state(q=0.8))
        assert position(actual) == pytest.approx(-1 + 4 * alpha)


def test_position_clamp_intersects_speed_curve_and_rechecks_current_speed():
    conditioner = Conditioner(manifest({"position_policy": "clamp", "torque_speed": {"joint": CURVE}}))
    result = conditioner.apply(command(4, kd=0, tau_min=-12, tau_max=12), state())
    assert position(result) == 1
    assert position(conditioner.limit(result, state(v=4))) == pytest.approx(0.6)
    assert position(conditioner.limit(result, state(v=6))) == 0
    with pytest.raises(AdapterError, match="empty"):
        conditioner.limit(result, state(q=3))


def test_continuous_joint_skips_only_the_position_clamp():
    profile = manifest({"position_policy": "clamp"})
    profile.document["limits"]["position"]["joint"] = None
    frame = command(4, kd=0, tau_min=-12, tau_max=12)
    assert position(Conditioner(profile).apply(frame, state())) == 4
    profile.document["conditioning"]["torque_speed"] = {"joint": CURVE}
    assert position(Conditioner(profile).apply(frame, state(v=4))) == pytest.approx(0.6)


def test_clamp_alone_and_transition_before_projection():
    assert position(Conditioner(manifest({"position_policy": "clamp"})).apply(command(-2), state())) == -1
    conditioner = Conditioner(manifest({"position_policy": "clamp", "transition": TRANSITION}))
    assert position(conditioner.apply(command(1.5), state(q=-1))) == 0


def test_match_by_name_and_preserve_target_order():
    profile = manifest({"torque_speed": {"joint": CURVE, "other": {**CURVE, "max_effort": 5}}})
    profile.document["joints"]["canonical_order"].append("other")
    sample = replace(state(), joints=(*state().joints, JointSample("other", 1, 0, 0)))
    raw = control(targets=(("other", pd(-3)), ("joint", pd(3, tau_max=12))))
    result = Conditioner(profile).apply(raw, sample)
    assert [(name, target.q_des) for name, target in result.targets] == [("other", 0.5), ("joint", 1.2)]
    with pytest.raises(AdapterError, match="exactly once"):
        Conditioner(profile).apply(raw, replace(sample, joints=state().joints * 2))


def test_numeric_overflow_cannot_be_masked_by_position_clamp():
    profile = manifest({"position_policy": "clamp", "torque_speed": {"joint": CURVE}})
    with pytest.raises(AdapterError, match="non-finite"):
        Conditioner(profile).apply(command(kd=10**200, dq_des=10**200), state())


@pytest.mark.parametrize("raw", [
    command(float("nan")), command(kp=0), command(kd=-1), command(tau_min=9),
    command(tau_ff=float("inf")), command(dq_des=True), control(),
])
def test_invalid_raw_target_cannot_be_repaired_by_clamping(raw):
    conditioner = Conditioner(manifest({"position_policy": "clamp"}))
    with pytest.raises(AdapterError):
        conditioner.apply(raw, state())


def test_invalid_sample_and_disjoint_effort_ranges_are_rejected():
    conditioner = Conditioner(manifest({"torque_speed": {"joint": CURVE}}))
    for sample in (state(v=float("nan")), state(q=False), replace(state(), joints=())):
        with pytest.raises(AdapterError):
            conditioner.apply(command(), sample)
    with pytest.raises(AdapterError, match="incompatible torque"):
        conditioner.apply(command(tau_min=1), state(v=7))


@pytest.mark.parametrize("spec", [
    {}, {"unknown": 1}, {"position_policy": "ignore"}, {"torque_speed": {}},
    {"torque_speed": {"other": CURVE}}, {"torque_speed": {"joint": {**CURVE, "unknown": 4}}},
    {"torque_speed": {"joint": {**CURVE, "rated_speed": 6}}},
    {"torque_speed": {"joint": {**CURVE, "rated_speed": 0}}},
    {"torque_speed": {"joint": {**CURVE, "max_effort": True}}},
    {"torque_speed": {"joint": {**CURVE, "no_load_speed": float("inf")}}},
    {"transition": {**TRANSITION, "from": "unknown"}},
    {"transition": {**TRANSITION, "duration_s": -1}},
    {"transition": {**TRANSITION, "nominal_positions": {"joint": False}}},
    {"gravity_guard": {**GUARD, "threshold_deg": 0}},
    {"gravity_guard": {**GUARD, "count_threshold": True}},
])
def test_reject_invalid_configuration(spec):
    with pytest.raises(AdapterError, match="conditioning"):
        validate_conditioning(manifest(spec).document)


@pytest.mark.parametrize("limits", [None, {}, {"joint": [1, 0]}, {"joint": [0, float("inf")]}])
def test_clamp_requires_complete_canonical_position_limits(limits):
    profile = manifest({"position_policy": "clamp"})
    profile.document["limits"]["position"] = limits
    with pytest.raises(AdapterError, match="limits.position"):
        Conditioner(profile)


def test_guard_uses_body_gravity_and_holds_final_reference(tmp_path):
    conditioner = guarded(tmp_path, "0,0,0,-1\n1,1,0,0\n")
    raw = command()
    assert conditioner.apply(raw, state()) is raw
    assert conditioner.limit(raw, state()) is raw
    for _ in range(3):
        assert conditioner.apply(raw, state(orientation=TILTED)) is raw
    with pytest.raises(AdapterError, match="gravity_guard triggered"):
        conditioner.limit(raw, state())


def test_guard_counts_consecutive_policy_frames_only_and_latches(tmp_path):
    conditioner = guarded(tmp_path, "0,0,0,-1\n", count=2)
    off = state(orientation=TILTED)
    conditioner.apply(command(), off)
    conditioner.apply(command(), state())
    conditioner.apply(command(), off)
    for _ in range(3):
        conditioner.limit(command(), off)
    with pytest.raises(AdapterError, match="triggered at frame 3"):
        conditioner.apply(command(), off)
    with pytest.raises(AdapterError, match="already triggered"):
        conditioner.apply(command(), state())


@pytest.mark.parametrize("orientation", [None, (0, 0, 0, 0), (1, 2), (1, 0, 0, float("nan"))])
def test_guard_rejects_missing_or_invalid_orientation_immediately(tmp_path, orientation):
    conditioner = guarded(tmp_path, "0,0,0,-1\n", count=3)
    with pytest.raises(AdapterError, match="IMU"):
        conditioner.apply(command(), state(orientation=orientation))


def test_invalid_input_flag_blocks_an_otherwise_valid_orientation(tmp_path):
    conditioner = guarded(tmp_path, "0,0,0,-1\n")
    with pytest.raises(AdapterError, match="invalid measured input"):
        conditioner.apply(command(), replace(state(), inputs=(InputStatus("imu", False),)))


@pytest.mark.parametrize("reference", ["/outside.csv", "../escape.csv", "a/../b.csv", r"C:\abs.csv", ""])
def test_reference_must_be_project_relative(reference):
    with pytest.raises(AdapterError, match="reference"):
        validate_conditioning(manifest({"gravity_guard": {**GUARD, "reference": reference}}).document)


def test_reference_read_is_deferred_and_cannot_escape_via_symlink(tmp_path):
    project = tmp_path / "project"
    project.mkdir()
    profile = manifest({"gravity_guard": GUARD}, profile_path(project))
    validate_conditioning(profile.document, profile.path)
    with pytest.raises(AdapterError, match="reference"):
        Conditioner(profile)
    outside = tmp_path / "gravity.csv"
    outside.write_text(HEADER + "0,0,0,-1\n", encoding="utf-8")
    (project / "gravity.csv").symlink_to(outside)
    with pytest.raises(AdapterError, match="within the project"):
        Conditioner(profile)


@pytest.mark.parametrize("rows", ["", "1,0,0,1", "0,0,0,0", "0,0,nan,-1", "0,0,text,1", "0,0,0,1,2"])
def test_bad_gravity_reference_rejected(tmp_path, rows):
    with pytest.raises(AdapterError, match="reference"):
        guarded(tmp_path, rows)


@pytest.mark.parametrize(("speed", "direction", "expected"), [
    (0, 1, 4), (0, -1, -3), (5, 1, 3), (-5.5, -1, -1.5), (6, 1, 0), (-6, -1, 0),
])
def test_simulated_effort_and_pd_inversion_use_the_same_intersection(speed, direction, expected):
    profile = manifest({"torque_speed": {"joint": CURVE}})
    conditioner = Conditioner(profile)
    curve = parse_torque_speed(profile.document)["joint"]
    raw = command(direction * 5, kp=10, kd=0.5, tau_ff=1, dq_des=0.2, tau_min=-3, tau_max=4)
    offset = 0.5 * (0.2 - speed) + 1
    result = conditioner.apply(raw, state(q=0.1, v=speed))
    assert (position(result) - 0.1) * 10 + offset == pytest.approx(expected)
    assert curve.clip((position(raw) - 0.1) * 10 + offset, speed, -3, 4) == expected
    assert (result.targets[0][1].tau_min, result.targets[0][1].tau_max) == (-3, 4)


def test_static_effort_can_make_the_position_intersection_empty():
    profile = manifest({"position_policy": "clamp", "torque_speed": {"joint": CURVE}})
    with pytest.raises(AdapterError, match="empty position"):
        Conditioner(profile).apply(command(kd=0, tau_min=-1, tau_max=1), state(q=1.2))


def test_simulator_and_device_use_the_same_curves_in_declared_order(tmp_path):
    other = {**CURVE, "max_effort": 8}
    names = ["joint", "other"]
    spec = {"other": other, "joint": CURVE}
    profile_path(tmp_path).write_text("calibration: [broken", encoding="utf-8")
    curves, check = load_simulation_limits(tmp_path, {"": {"jointNames": names, "torqueSpeed": spec}})
    assert not check and list(curves) == names
    assert curves == parse_torque_speed({"joints": {"canonical_order": names},
                                         "conditioning": {"torque_speed": spec}})
    assert curves["joint"].bounds(4) == (-12, 6)
    assert curves["other"].bounds(-4) == (-4, 8)


def test_simulation_never_loads_an_inactive_preset_or_the_device_profile(tmp_path):
    profile_path(tmp_path).write_text("simulation: {limit_pd_target_to_joint_range: false}")
    (tmp_path / "unused.preset.yaml").write_text("kind: robot\ntorqueSpeed: null\n")
    (tmp_path / "config/runtime.yaml").write_text("unrelated: [other format")
    assert load_simulation_limits(tmp_path, {"": {}}) == (None, False)
    assert load_simulation_limits(tmp_path, {}) == (None, False)


@pytest.mark.parametrize("preset", [
    {"torqueSpeed": {}}, {"jointNames": ["joint"], "torqueSpeed": None},
    {"jointNames": ["joint"], "torqueSpeed": {"other": CURVE}},
    {"jointNames": ["joint", "joint"], "torqueSpeed": {"joint": CURVE}},
    {"jointNames": ["joint"], "torqueSpeed": {"joint": {**CURVE, "rated_speed": 0}}},
    {"jointNames": ["joint"], "torqueSpeed": {"joint": CURVE}, "actionDimension": 2},
])
def test_invalid_preset_curves_never_silently_disable_limiting(preset):
    with pytest.raises(AdapterError, match="torqueSpeed|jointNames"):
        load_simulation_limits(None, {"": preset})


def test_conflicting_presets_require_a_common_choice_and_ignore_passive_robots(tmp_path):
    presets = {"": {"limitPdTargetToJointRange": True}, "r1_": {"limitPdTargetToJointRange": False}}
    with pytest.raises(AdapterError, match="conflicting"):
        load_simulation_limits(tmp_path, presets)
    presets["r1_"]["actionDimension"] = 0
    assert load_simulation_limits(tmp_path, presets) == (None, True)


def test_only_declared_nested_position_limits_enable_legacy_implicit_check(tmp_path):
    preset = {"jointNames": ["joint"], "actionDimension": 1}
    positions = {"joint": [-1, 1]}
    assert load_simulation_limits(tmp_path, {"": preset}) == (None, False)
    assert load_simulation_limits(tmp_path, {"": {**preset, "jointPositionLimits": positions}}) == (None, False)
    preset["limits"] = {"position": positions}
    assert load_simulation_limits(tmp_path, {"": preset}) == (None, True)
    preset["limitPdTargetToJointRange"] = False
    assert load_simulation_limits(tmp_path, {"": preset}) == (None, False)


def test_legacy_runtime_flag_only_fills_an_omitted_preset_choice(tmp_path):
    (tmp_path / "config").mkdir()
    (tmp_path / "config/runtime.yaml").write_text("limit_pd_target_to_joint_range: true\n")
    with pytest.warns(UserWarning, match="deprecated"):
        assert load_simulation_limits(tmp_path, {"": {}}) == (None, True)
        assert load_simulation_limits(tmp_path, {"": {"limitPdTargetToJointRange": False}}) == (None, False)
    (tmp_path / "config/runtime.yaml").write_text("limit_pd_target_to_joint_range: false\n")
    preset = {"jointNames": ["joint"], "actionDimension": 1, "limits": {"position": [-1, 1]}}
    with pytest.warns(UserWarning, match="deprecated"):
        assert load_simulation_limits(tmp_path, {"": preset}) == (None, False)


@pytest.mark.parametrize("arguments", [
    (True, 0), (math.inf, 0), (0, math.nan), (0, 1, 4, 2),
    (0, 6, 1, 2), (1, 0, -math.inf, 2), (1, 0, 0, False),
])
def test_invalid_effort_or_bounds_rejected_before_clipping(arguments):
    with pytest.raises(AdapterError):
        TorqueSpeed(**CURVE).clip(*arguments)


def test_direct_effort_rechecks_signed_curve_in_joint_space():
    conditioner = Conditioner(manifest({"torque_speed": {"joint": CURVE}}))
    command = control(mode=EFFORT, targets=(("joint", Effort(9.0)),))
    assert conditioner.apply(command, state(v=4)).targets == (("joint", Effort(6.0)),)
    assert conditioner.limit(command, state(v=6)).targets == (("joint", Effort(0.0)),)
    assert conditioner.limit(command, state(v=-6)).targets == command.targets

# -- simulation preset limits -----------------------------------------


pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")

PRESET_CURVE = {"max_effort": 0.5, "rated_speed": 2, "no_load_speed": 6}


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


@pytest.mark.parametrize("web", [True, False])
def test_pd_budget_is_checked_against_the_preset_before_motor_clipping(tmp_path, web):
    path = arm(tmp_path)
    xml = path / "assets/robot.xml"
    xml.write_text(xml.read_text().replace('<joint name="joint0"', '<joint actuatorfrcrange="-1 2" name="joint0"')
                   .replace('<motor joint="joint0"', '<motor forcerange="-2 1.5" joint="joint0"'))
    with closing(CompiledProject(path)) as project:
        physics = project.physics
        project.prepare(browser_info(physics.model) if web else None)
        sample = SimAdapter(physics.model, physics.data).snapshot()
        sample = browser_state(sample) if web else sample
        result = project.compute(sample, simulation=True)
        command = frame(project, sample, result)
        if web:
            pd_output = command.output["substepPd"]
            assert (pd_output["effortMin"][0], pd_output["effortMax"][0]) == (-1, 1.5)
        else:
            target = dict(command.targets)["joint0"]
            assert (target.tau_min, target.tau_max) == (-1, 1.5)
        assert result.substep_pd["effort_max"][0] == 5
        result.substep_pd["effort_max"][0] = 6
        with pytest.raises(AdapterError, match="effort range"):
            frame(project, sample, result)
        result.substep_pd["effort_max"][0] = 5
        result.substep_pd["effort_min"][0] = 3
        with pytest.raises(AdapterError, match="empty PD"):
            frame(project, sample, result)


@pytest.mark.parametrize("web", [True, False])
@pytest.mark.parametrize(("servo", "field"), [('position kp="10"', "position"), ('velocity kv="10"', "velocity")])
def test_native_servo_bounds_and_slew_are_in_joint_units(tmp_path, web, servo, field):
    path = arm(tmp_path, raw=True, position=[-.5, .5], velocity=[-.5, .5], effort=[-.1, .1], slew=1.)
    xml = path / "assets/robot.xml"
    xml.write_text(xml.read_text().replace("<motor ", f'<{servo} gear="-2" '))
    with closing(CompiledProject(path)) as project:
        physics = project.physics
        project.prepare(browser_info(physics.model) if web else None)
        adapter = SimNode(MemoryBus(), project).adapter
        sample = adapter.snapshot()
        sample = browser_state(sample) if web else sample
        result = project.compute(sample, simulation=True)
        result.control[:] = [1.1, .2]
        with pytest.raises(AdapterError, match="limits." + field):
            frame(project, sample, result)
        result.control[0] = .9
        command = frame(project, sample, result)
        if web:
            assert command.output["ctrl"] == pytest.approx([.9, .2])
        else:
            assert dict(command.targets)["joint0"].ctrl == pytest.approx(.9)
        result.control[0] = .5
        with pytest.raises(AdapterError, match="slew"):
            frame(project, replace(sample, stamp=.02), result)
        raw = control(mode=MUJOCO_CTRL, targets=(("joint0", MujocoCtrl(1.1)), ("joint1", MujocoCtrl(0.))))
        assert field in adapter.command(raw).reason
        assert adapter.command(replace(raw, targets=(("joint0", MujocoCtrl(.9)), raw.targets[1]))).accepted


@pytest.mark.parametrize("legacy", [True, False])
def test_mixed_motor_curve_leaves_servo_targets_untouched(tmp_path, legacy):
    path = arm(tmp_path, raw=True)
    file = path / "arm.preset.yaml"
    preset = yaml.safe_load(file.read_text())
    (preset if legacy else preset["limits"])["torqueSpeed"] = {name: dict(PRESET_CURVE) for name in preset["jointNames"]}
    file.write_text(yaml.safe_dump(preset))
    xml = path / "assets/robot.xml"
    xml.write_text(xml.read_text().replace('<motor joint="joint0"', '<position kp="10" joint="joint0"'))
    with pytest.warns(UserWarning, match="native servos"):
        with ControlHost(path) as host:
            host.start()
            host.tick()
            assert host.accepted == 1
            assert host.adapter.data.ctrl == pytest.approx([.9, -.5])
        with closing(CompiledProject(path)) as project:
            project.physics.step_substeps(1, ctrl=[.9, -1.4])
            assert project.physics.data.ctrl == pytest.approx([.9, -.5])


def test_geared_motor_curve_uses_signed_joint_units_on_each_substep(tmp_path):
    path = arm(tmp_path, raw=True, torqueSpeed={"joint0": PRESET_CURVE, "joint1": PRESET_CURVE})
    xml = path / "assets/robot.xml"
    xml.write_text(xml.read_text().replace('<motor joint="joint0"', '<motor gear="-2" joint="joint0"'))
    with closing(CompiledProject(path)) as project:
        adapter = SimNode(MemoryBus(), project).adapter
        command = control(mode=MUJOCO_CTRL, targets=(("joint0", MujocoCtrl(1.)), ("joint1", MujocoCtrl(0.))))
        assert adapter.command(command).accepted
        for speed, expected in [(-6, 0), (-4, .125), (6, .25)]:
            adapter.data.qvel[0] = speed
            adapter._substep()
            assert adapter.data.ctrl[0] == pytest.approx(expected)
        illegal = replace(command, sequence=2, targets=(("joint0", MujocoCtrl(3.)), command.targets[1]))
        assert "limits.effort" in adapter.command(illegal).reason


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
    curves = {"joint1": dict(PRESET_CURVE, max_effort=1), "joint0": PRESET_CURVE}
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
        f'"jointNames": ["hinge"], "limits": {{"effort": [-2, 2], "torqueSpeed": {{"hinge": {PRESET_CURVE}}}}}, '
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
    path = arm(tmp_path, raw=True, torqueSpeed={"joint0": dict(PRESET_CURVE), "joint1": dict(PRESET_CURVE)})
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
    preset = path / "arm.preset.yaml"
    config = yaml.safe_load(preset.read_text())
    del config["limitPdTargetToJointRange"]
    preset.write_text(yaml.safe_dump(config))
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
              "limits": {"torqueSpeed": {"hinge": dict(PRESET_CURVE, rated_speed=6)}}}
    with pytest.raises(AdapterError, match=r"limits.torqueSpeed.hinge"):
        load_simulation_limits(None, {"": config})


@pytest.mark.parametrize("web", [True, False])
def test_pd_feedforward_survives_browser_and_joint_output_checks(tmp_path, web):
    path = arm(tmp_path)
    source = path / "controller.py"
    source.write_text(source.read_text().replace("target=", "tau_ff=[.125, -.25], target="))
    with closing(CompiledProject(path)) as project:
        physics = project.physics
        project.prepare(browser_info(physics.model) if web else None)
        sample = SimAdapter(physics.model, physics.data).snapshot()
        sample = browser_state(sample) if web else sample
        result = project.compute(sample, simulation=True)
        command = frame(project, sample, result)
        if web:
            assert command.output["substepPd"]["tauFf"] == [.125, -.25]
        else:
            assert [target.tau_ff for _, target in command.targets] == [.125, -.25]
        result.substep_pd["tau_ff"][1] = np.nan
        with pytest.raises(AdapterError, match="tau_ff"):
            frame(project, sample, result)
