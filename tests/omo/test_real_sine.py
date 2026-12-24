"""Exercise calibration with the existing fictional supervisor and measured recordings."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from omo._errors import AdapterError, AuthorityError, ManifestError
from omo.adapter import load_manifest
from omo.adapter.manifest import _validate_profile
from omo.contract import IDLE, POSITION_PD, InputStatus, JointSample, RobotState
from omo.real.proposals import output_gate
from omo.real.ros_port import require_output
from omo.real.samples import map_recording
from omo.real.sine import Sine, calibration_gains
from tests.omo.conftest import EXAMPLE, direct_document
from tests.omo.deployment_fixture import write_deployment
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import rig as rig

SETTINGS = {"joint": "joint1", "amplitude": .1, "frequency": 1, "duration": 1}


@pytest.fixture
def bench(rig):
    profile = rig.guard.manifest
    profile.document["behaviors"]["hold"] = {
        "mode": POSITION_PD, "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": .5, "joint1": .8},
    }
    rig.first, rig.second = map_recording(profile, "demo", rig.report)
    return rig


def test_sine_holds_first_measurement_and_finishes(bench):
    sine = Sine(bench.guard.manifest, SETTINGS)
    # A read-only preflight must never become the actual command origin.
    sine.check_origin({"joint0": -.5, "joint1": .6})
    with pytest.raises(AuthorityError):
        sine.tick(bench.guard, bench.first)
    guard = arm(bench)
    # Advance the same supervised session at a controllable clock cadence.
    for index in range(21):
        bench.clock.now = index / 20
        guard.tick(replace(bench.health, stamp=bench.clock()))
        frame = sine.tick(guard, bench.first if index == 0 else bench.second)
        if index == 20:
            assert frame is None
            break
        assert frame.expires_at == bench.clock() + guard.ttl
        assert frame.sequence == index + 1
        targets = dict(frame.targets)
        assert targets["joint0"].q_des == pytest.approx(.1)  # later measurement differs
        assert targets["joint0"].kp == 10 and targets["joint1"].kp == 20
        assert targets["joint1"].kd == .8
        assert all(t.dq_des == t.tau_ff == 0 for t in targets.values())
        if index % 5 == 0:
            assert targets["joint1"].q_des == pytest.approx([.3, .4, .3, .2][index // 5])
        guard.submit(frame)
        guard.confirm_sent(frame)


def _calibration_guard(bench):
    bench.guard.manifest = bench.guard.manifest.for_live("demo", calibration=True)
    bench.guard.ttl = .04
    bench.report["endpoints"] = [ep for ep in bench.report["endpoints"] if ep["role"] != "imu"]
    return arm(bench)


def test_calibration_starts_at_first_write_not_arming_or_preparation(bench):
    bench.guard.manifest.document["protection"]["sender_watchdog"]["target_timeout_s"] = .04
    guard = _calibration_guard(bench)
    sine = Sine(guard.manifest, SETTINGS)
    bench.clock.now = .1
    guard.tick(replace(bench.health, stamp=bench.clock()))
    first = sine.tick(guard, bench.first)
    guard.submit(first)
    assert sine.elapsed == 0 and guard.first_control_at is None
    bench.clock.sleep(.034)
    guard.confirm_sent(first)
    assert guard.first_control_at == pytest.approx(.134)
    bench.clock.sleep(.002)
    second = sine.tick(guard, bench.first)
    assert sine.elapsed == pytest.approx(.002)
    guard.submit(second)
    bench.clock.sleep(.005)  # past the first proposal's expiry, 7 ms after its write
    guard.confirm_sent(second)
    assert guard.phase == "active" and guard.first_control_at == pytest.approx(.134)
    bench.clock.sleep(.041)
    guard.tick(replace(bench.health, stamp=bench.clock()))
    assert guard.phase == "stopping" and guard.reason == "command expired"


def test_slow_first_frame_cannot_publish_an_expired_target(bench):
    guard = _calibration_guard(bench)
    first = Sine(guard.manifest, SETTINGS).tick(guard, bench.first)
    guard.submit(first)
    bench.clock.sleep(.041)
    guard.tick(replace(bench.health, stamp=bench.clock()))
    assert guard.phase == "stopping" and guard.reason == "command expired"
    assert guard.first_control_at is None


def test_sine_uses_preset_and_joint_feedback_without_imu_or_final_calibration():
    profile = load_manifest(EXAMPLE)
    profile.document["calibration"]["version"] = None
    profile = replace(profile, pending=(*profile.pending, "calibration.version"),
                      live_mode="calibration", live_device="demo")
    assert profile.calibration is None
    assert profile.permits_sensor_coordinates("demo")
    assert profile.document["behaviors"]["hold"] is None
    assert profile.document["limits"]["slew"] is None
    guard = SimpleNamespace(manifest=profile, target="demo", phase="armed", generation=1,
                            session="bench", ttl=.1, clock=lambda: 0., first_control_at=None)
    state = RobotState("demo", 1, 1, 0., IDLE, (JointSample("joint0", .2, 0., 0.), JointSample("joint1", -.3, 0., 0.)),
                       (InputStatus("joint_state", True),))
    frame = Sine(profile, SETTINGS).tick(guard, state)
    targets = dict(frame.targets)
    assert [(t.q_des, t.kp, t.kd) for t in targets.values()] == [(.2, 10, .5), (-.3, 20, .8)]


@pytest.mark.parametrize("explicit", [False, True])
def test_calibration_and_policy_distinguish_device_bounds_from_preset(bench, explicit):
    manifest = load_manifest(EXAMPLE)
    if explicit:
        # The internal contract distinguishes an explicit device constraint
        # from a preset range, whose zero is not known during calibration.
        manifest = replace(manifest, control=replace(manifest.control, explicit_position_limits=True))
        manifest.document["limits"]["position"] = {"joint0": [-1, 1], "joint1": [-1, 1]}
    profile = manifest.for_live("demo", calibration=True)
    policy = manifest.for_live("demo")
    for joint in output_gate(policy, bench.first).joints.values():
        assert joint.position.high == (1 if explicit else 2)
    for joint in output_gate(profile, bench.first).joints.values():
        assert (joint.position is not None) is explicit
    sine = Sine(profile, SETTINGS)
    if explicit:
        with pytest.raises(AdapterError, match="joint0: hold position.*joint1: sine range"):
            sine.check_origin({"joint0": 1.1, "joint1": .95})
    else:
        sine.check_origin({"joint0": 2.1, "joint1": 1.95})
    with pytest.raises(AdapterError, match="invalid measured origin"):
        sine.check_origin({"joint0": float("nan"), "joint1": 0.})
    guard = SimpleNamespace(manifest=profile, target="demo", phase="armed", generation=1,
                            session="test", ttl=.1, clock=lambda: 0., first_control_at=None)
    sine.tick(guard, bench.first)
    held, moving = bench.first.joints
    with pytest.raises(AdapterError, match="invalid measured position"):
        sine.tick(guard, replace(bench.first, joints=(replace(held, position=float("inf")), moving)))
    with pytest.raises(AdapterError, match="measured position" if explicit else "PD effort"):
        sine.tick(guard, replace(bench.first, joints=(replace(held, position=3.), moving)))


def test_explicit_hold_overrides_preset_and_invalid_overrides_do_not_fall_back():
    profile = load_manifest(EXAMPLE)
    hold = {"mode": POSITION_PD, "kp": {"joint0": 4, "joint1": 5}, "kd": {"joint0": 0., "joint1": .3}}
    profile.document["behaviors"]["hold"] = hold
    assert calibration_gains(profile) == {"kp": hold["kp"], "kd": hold["kd"]}
    del hold["kp"]["joint1"]
    with pytest.raises(AdapterError, match=r"behaviors.hold.kp"):
        Sine(profile, SETTINGS)


def test_no_fabricated_defaults_without_a_preset_or_hold():
    profile = replace(load_manifest(EXAMPLE), control=None)
    with pytest.raises(AdapterError, match=r"robot.preset or behaviors.hold"):
        calibration_gains(profile)


def test_preset_gains_respect_device_limits():
    profile = load_manifest(EXAMPLE)
    profile.document["limits"]["gains"]["kp"]["joint1"] = [0., 19.]
    with pytest.raises(AdapterError, match="joint1: kp"):
        calibration_gains(profile)


def test_optional_slew_does_not_disable_peak_velocity_checks(bench):
    profile = bench.guard.manifest
    del profile.document["limits"]["slew"]
    Sine(profile, SETTINGS)
    profile.document["limits"]["velocity"]["joint1"] = [-.2, 5.]
    with pytest.raises(AdapterError, match="joint1: peak velocity"):
        Sine(profile, SETTINGS)


def test_missing_velocity_only_blocks_calibration_and_is_not_a_request_parameter(tmp_path):
    doc = direct_document()
    del doc["limits"]["velocity"], doc["limits"]["gains"]
    profile = write_deployment(tmp_path, doc)
    assert not require_output(profile, "demo").output_pending
    with pytest.raises(AdapterError, match="sine_max_velocity or limits.velocity"):
        require_output(profile, "demo", calibration=True)
    with pytest.raises(AdapterError, match="expected joint"):
        Sine(profile, dict(SETTINGS, sine_max_velocity=99))


@pytest.mark.parametrize("cap", [1., {"joint0": 0.3, "joint1": 1.}])
def test_calibration_speed_is_device_bound_without_completed_calibration(tmp_path, cap):
    doc = direct_document()
    del doc["limits"]["velocity"], doc["limits"]["gains"]
    doc["calibration"] = {"sine_max_velocity": cap}
    with pytest.raises(ManifestError, match="device_id"):
        write_deployment(tmp_path, doc)
    doc["calibration"]["device_id"] = "demo"
    profile = write_deployment(tmp_path, doc)
    assert profile.calibration is None
    with pytest.raises(AdapterError, match="device_id"):
        require_output(profile, "other", calibration=True)
    with pytest.raises(AdapterError, match="device_id"):
        Sine(profile.for_live("other", calibration=True), SETTINGS)
    live = require_output(profile, "demo", calibration=True)
    sine = Sine(live, SETTINGS)
    with pytest.raises(AdapterError, match="peak velocity"):
        Sine(live, dict(SETTINGS, frequency=2))
    with pytest.raises(AdapterError, match="amplitude PD effort"):
        Sine(live, dict(SETTINGS, amplitude=.4, frequency=.1))
    with pytest.raises(AdapterError, match="half the command rate"):
        Sine(live, dict(SETTINGS, amplitude=.0001, frequency=100))
    guard = SimpleNamespace(manifest=live, target="demo", phase="armed", generation=1,
                            session="test", ttl=.1, clock=lambda: 0., first_control_at=None)
    state = RobotState("demo", 1, 1, 0., IDLE, (JointSample("joint0", .2, 0., 0.), JointSample("joint1", -.3, 0., 0.)),
                       (InputStatus("joint_state", True),))
    sine.tick(guard, state)
    for index in (0, 1):
        samples = list(state.joints)
        samples[index] = replace(samples[index], velocity=-1.1)
        with pytest.raises(AdapterError, match=f"joint{index}: measured velocity"):
            sine.tick(guard, replace(state, joints=tuple(samples)))


@pytest.mark.parametrize("cap", [0, True, -1, None, float("inf"), [1], {}, {"joint0": 1},
                                {"joint0": 1, "joint1": 0}, {"joint0": 1, "joint1": 1, "extra": 1}])
def test_invalid_sine_velocity_overrides_are_rejected(cap):
    doc = direct_document()
    doc["calibration"]["sine_max_velocity"] = cap
    with pytest.raises(ManifestError, match="sine_max_velocity"):
        _validate_profile(doc)


def test_sine_velocity_intersects_configured_limits_in_both_directions():
    profile = load_manifest(EXAMPLE).for_live("demo", calibration=True)
    profile.document["calibration"]["sine_max_velocity"] = 1.
    Sine(profile, SETTINGS)
    for bounds in ([-.2, 5.], [-5., .2]):
        profile.document["limits"]["velocity"]["joint1"] = bounds
        with pytest.raises(AdapterError, match="peak velocity"):
            Sine(profile, SETTINGS)
    profile.document["limits"]["velocity"]["joint1"] = [-5., 5.]
    with pytest.raises(AdapterError, match="peak velocity"):
        Sine(profile, dict(SETTINGS, frequency=2))


@pytest.mark.parametrize("bad", [
    {"joint": "B"}, {"joint": "unknown"}, {"amplitude": 0}, {"amplitude": float("nan")},
    {"frequency": True}, {"frequency": 100}, {"amplitude": .2}, {"duration": -1},
    {"duration": float("inf")}, {"kp": 15}, {"offset": .01},
])
def test_sine_rejects_invalid_request_before_takeover(bench, bad):
    with pytest.raises(AdapterError):
        Sine(bench.guard.manifest, {**SETTINGS, **bad})


@pytest.mark.parametrize("defect", ["gain limit", "missing gain", "velocity", "slew", "zero torque"])
def test_sine_requires_configured_pd_and_symmetric_motion(bench, defect):
    doc = bench.guard.manifest.document
    if defect == "gain limit":
        doc["behaviors"]["hold"]["kp"]["joint0"] = 200
    elif defect == "missing gain":
        del doc["behaviors"]["hold"]["kd"]["joint1"]
    elif defect == "velocity":
        doc["limits"]["velocity"]["joint1"] = [-.2, 5]
    elif defect == "slew":
        doc["limits"]["slew"]["joint1"] = .1
    else:
        doc["limits"]["effort"]["joint1"] = [.01, 1]
    with pytest.raises(AdapterError):
        Sine(bench.guard.manifest, SETTINGS)


@pytest.mark.parametrize("field,unit", [("effort", "Nm"), ("velocity", "rad/s")])
def test_sine_requires_position_even_for_a_valid_command_layout(bench, field, unit):
    doc = bench.guard.manifest.document
    doc["io"]["joint_command"].update(fields={field: field}, units={field: unit})
    with pytest.raises(AdapterError, match="position output"):
        Sine(_validate_profile(doc), SETTINGS)


def test_sine_requires_position_for_the_held_joint_too(bench):
    doc = bench.guard.manifest.document
    spec = doc["io"].pop("joint_command")
    del spec["units"]
    doc["io"]["outputs"] = {
        "moving": dict(spec, joint="joint1", fields={"position": "q"}),
        "held": dict(spec, joint="joint0", topic="/bench/hold", fields={"velocity": "dq"}),
    }
    profile = _validate_profile(doc)
    assert profile.controller_modes == (POSITION_PD,)
    with pytest.raises(AdapterError, match="position output"):
        Sine(profile, SETTINGS)
    doc["io"]["outputs"]["held"]["fields"]["position"] = "q"
    Sine(_validate_profile(doc), SETTINGS)


@pytest.mark.parametrize("defect", [
    "origin", "speed", "effort", "bad order", "wrong target", "simulated", "missing joints", "drift",
])
def test_sine_checks_measured_origin_and_live_limits(bench, defect):
    sine = Sine(bench.guard.manifest, SETTINGS)
    state = bench.first
    guard = arm(bench)
    held, moving = state.joints
    if defect == "origin":
        state = replace(state, joints=(held, replace(moving, position=1.96)))
    elif defect == "speed":
        state = replace(state, joints=(replace(held, velocity=10), moving))
    elif defect == "effort":
        state = replace(state, joints=(held, replace(moving, effort=-15)))
    elif defect == "bad order":
        state = replace(state, joints=(moving, held))
    elif defect == "wrong target":
        state = replace(state, target_id="another")
    elif defect == "simulated":
        state = replace(state, qpos=(0, 0))
    elif defect == "missing joints":
        state = replace(state, inputs=(InputStatus("imu", True),))
    else:
        sine.tick(guard, state)
        state = replace(state, joints=(held, replace(moving, position=-.5)))
    with pytest.raises(AdapterError):
        sine.tick(guard, state)
