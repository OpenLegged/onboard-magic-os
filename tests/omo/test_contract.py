"""The output gate: one function guards normal and stop frames, and repairs
nothing. What it lets through is exactly what an adapter may execute."""
import math

import pytest

from omo.contract import (
    CONTROL,
    EFFORT,
    POSITION_PD,
    STOP,
    CommandFrame,
    Effort,
    Gate,
    JointLimits,
    PositionPd,
    Range,
    check_frame,
    torque,
)
from tests.omo.conftest import control, pd, stop

LIMITS = {
    "hip": JointLimits(
        position=Range(-1.0, 1.0), velocity=Range(-10.0, 10.0), effort=Range(-5.0, 5.0),
        kp=Range(0.0, 30.0), kd=Range(0.0, 2.0),
    ),
    "knee": JointLimits(),
}


BOTH = (("hip", pd(q_des=0.2)), ("knee", pd(kp=20.0)))


def gate(**changes) -> Gate:
    base = dict(
        target_id="sim", generation=1, modes=("effort", "position_pd"),
        joints=LIMITS, session=None, last_sequence=-1,
    )
    base.update(changes)
    return Gate(**base)


def frame(sequence=1, expires_at=1.0, targets=BOTH, **changes) -> CommandFrame:
    return control(sequence, targets, expires_at=expires_at, **changes)


def test_a_complete_control_frame_passes():
    assert check_frame(frame(), gate(), now=0.0) is None


def test_an_effort_frame_passes_within_the_effort_range():
    targets = (("hip", Effort(1.0)), ("knee", Effort(-2.0)))
    assert check_frame(frame(mode=EFFORT, targets=targets), gate(), now=0.0) is None


def test_an_effort_above_the_effort_range_is_refused():
    targets = (("hip", Effort(6.0)), ("knee", Effort(0.0)))
    refusal = check_frame(frame(mode=EFFORT, targets=targets), gate(), now=0.0)
    assert refusal == "joint 'hip': tau 6 is outside [-5, 5]"


def test_a_frame_is_executable_up_to_its_expiry():
    assert check_frame(frame(expires_at=0.5), gate(), now=0.5 - 1e-9) is None
    assert check_frame(frame(expires_at=0.5), gate(), now=0.5) == (
        "expired at 0.5 s; the adapter clock reads 0.5 s"
    )


@pytest.mark.parametrize(("frame_changes", "gate_changes", "refusal"), [
    ({"target_id": "real"}, {},
     "target mismatch: the frame is for 'real', this adapter is 'sim'"),
    ({"generation": 2}, {},
     "stale generation: the frame is from generation 2, the adapter is on 1"),
    ({}, {"session": "s2"},
     "session mismatch: the frame is from session 's1', control is held by 's2'"),
    ({"sequence": 4}, {"last_sequence": 4},
     "old sequence 4: the last applied is 4; a resend does not extend a command"),
    ({"sequence": 3}, {"last_sequence": 4},
     "old sequence 3: the last applied is 4; a resend does not extend a command"),
    ({"mode": EFFORT, "targets": (("hip", Effort(1.0)), ("knee", Effort(-2.0)))},
     {"modes": (POSITION_PD,)},
     "mode 'effort' is not supported; this adapter takes position_pd"),
    ({"targets": (("hip", pd()), ("knee", pd()), ("toe", pd()))}, {},
     "joint 'toe': not authorized; authorized joints are hip, knee"),
    ({"targets": (("hip", pd()), ("hip", pd()), ("knee", pd()))}, {},
     "joint 'hip': named twice in one frame"),
    ({"targets": (("hip", pd()),)}, {}, "frame names 1 of 2 joints; missing: knee"),
])
def test_frames_this_adapter_may_not_execute(frame_changes, gate_changes, refusal):
    assert check_frame(frame(**frame_changes), gate(**gate_changes), now=0.0) == refusal


@pytest.mark.parametrize(("joint", "target", "refusal"), [
    ("hip", pd(q_des=1.5), "joint 'hip': q_des 1.5 is outside [-1, 1]"),
    ("hip", pd(dq_des=-12.0), "joint 'hip': dq_des -12 is outside [-10, 10]"),
    ("hip", pd(kp=40.0), "joint 'hip': kp 40 is outside [0, 30]"),
    ("hip", pd(kd=3.0), "joint 'hip': kd 3 is outside [0, 2]"),
    ("knee", pd(kp=-1.0), "joint 'knee': kp and kd must not be negative"),
    ("knee", pd(kd=-0.1), "joint 'knee': kp and kd must not be negative"),
    ("knee", pd(tau_min=6.0, tau_max=3.0), "joint 'knee': tau_min 6 is above tau_max 3"),
    ("hip", pd(tau_min=-5.0, tau_max=8.0),
     "joint 'hip': the torque range [-5, 8] is wider than the effort range [-5, 5]"),
    ("hip", pd(tau_min=-100.0, tau_max=5.0),
     "joint 'hip': the torque range [-100, 5] is wider than the effort range [-5, 5]"),
])
def test_a_value_outside_a_declared_limit_is_refused_not_clipped(joint, target, refusal):
    other = ("knee", pd()) if joint == "hip" else ("hip", pd())
    assert check_frame(frame(targets=((joint, target), other)), gate(), now=0.0) == refusal


def test_a_joint_without_a_declared_limit_takes_any_finite_value():
    targets = (("hip", pd()), ("knee", pd(q_des=7.0, kp=1000.0, tau_max=1e6)))
    assert check_frame(frame(targets=targets), gate(), now=0.0) is None


@pytest.mark.parametrize(("frame", "problem"), [
    ("frame", "frame: not a CommandFrame"),
    (frame(session=""), "frame.session: must be a non-empty string"),
    (frame(sequence=True), "frame.sequence: must be a non-negative integer"),
    (frame(generation=-1), "frame.generation: must be a non-negative integer"),
    (frame(expires_at=float("nan")), "frame.expires_at: must be a number of seconds"),
    (frame(expires_at="soon"), "frame.expires_at: must be a number of seconds"),
    (frame(expires_at=float("inf")), "frame.expires_at: must be a number of seconds"),
    (CommandFrame("sim", 1, "s1", "omo", "run", 1, 1.0, "brake"),
     "frame.kind: 'brake' is not one of control, stop"),
    (CommandFrame("sim", 1, "s1", "omo", "run", 1, 1.0, STOP, POSITION_PD, ()),
     "frame: a stop frame carries no mode and no targets"),
    (frame(mode="velocity"), "frame.mode: 'velocity' is not one of effort, position_pd, mujoco_ctrl, substep_pd"),
    (frame(targets=()), "frame.targets: must be a non-empty list of (joint name, target)"),
    (frame(targets=(("hip", pd()), ("knee",))),
     "frame.targets: each entry is a (joint name, target) pair"),
    (frame(mode=EFFORT, targets=(("hip", PositionPd(0, 0, 1, 1, 0, -1, 1)),)),
     "joint 'hip': effort frames carry Effort targets"),
    (frame(targets=(("hip", pd(kp=float("nan"))), ("knee", pd()))),
     "joint 'hip': kp must be a finite number"),
    (frame(mode=EFFORT, targets=(("hip", Effort(float("inf"))),)),
     "joint 'hip': tau must be a finite number"),
])
def test_a_malformed_frame_is_refused_with_its_fault_named(frame, problem):
    assert check_frame(frame, gate(), now=0.0) == problem


def test_a_stop_frame_is_not_held_to_sequence_expiry_or_limits():
    held = gate(session="s1", last_sequence=9)
    assert check_frame(stop(sequence=0), held, now=3600.0) is None


@pytest.mark.parametrize(("frame", "adapter", "refusal"), [
    (stop(session="s2"), gate(session="s1"),
     "session mismatch: the frame is from session 's2', control is held by 's1'"),
    (stop(generation=0), gate(),
     "stale generation: the frame is from generation 0, the adapter is on 1"),
    (stop(target_id="real"), gate(),
     "target mismatch: the frame is for 'real', this adapter is 'sim'"),
])
def test_a_stop_frame_still_belongs_to_one_robot_generation_and_session(frame, adapter, refusal):
    assert check_frame(frame, adapter, now=0.0) == refusal


def test_torque_is_the_contract_formula():
    target = pd(q_des=0.3, dq_des=0.4, kp=10.0, kd=0.5, tau_ff=0.25)
    assert torque(POSITION_PD, target, 0.1, -0.2) == pytest.approx(2.55)
    assert torque(EFFORT, Effort(-1.75), 0.1, -0.2) == -1.75


@pytest.mark.parametrize(("position", "expected"), [
    (1.0, -6.0),
    (-1.0, 6.0),
])
def test_the_controllers_own_torque_bounds_hold(position, expected):
    target = pd(q_des=0.0, kp=10.0, kd=0.0, tau_min=-6.0, tau_max=6.0)
    assert torque(POSITION_PD, target, position, 0.0) == expected


def test_a_state_that_is_not_usable_does_not_become_a_torque():
    assert math.isnan(torque(POSITION_PD, pd(), float("nan"), 0.0))


def test_stop_frames_carry_no_mode():
    assert (stop().kind, stop().mode, stop().targets) == (STOP, "", ())
    assert frame().kind == CONTROL
