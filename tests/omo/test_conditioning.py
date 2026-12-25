"""Offline policy-frame shaping, using a small synthetic device."""

import math
from dataclasses import replace

import pytest

from omo._errors import AdapterError
from omo.adapter.manifest import Manifest
from omo.contract import EFFORT, IDLE, Effort, ImuSample, InputStatus, JointSample, RobotState
from omo.real.conditioning import Conditioner, validate_conditioning
from omo.torque_speed import TorqueSpeed, load_simulation_limits, parse_torque_speed
from tests.omo.conftest import control, pd, profile_path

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
