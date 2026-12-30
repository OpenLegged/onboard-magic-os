"""The measured-state IPC layout contains neither a project nor display data."""

import math
import struct
from dataclasses import replace
from types import SimpleNamespace

import pytest

from omo._errors import AuthorityError
from omo.contract import EFFORT, IDLE, POSITION_PD, ImuSample, InputStatus, JointSample, RobotState
from omo.real.step_wire import StepWire
from tests.omo.conftest import control, pd, stop

NAMES = ("joint0", "joint1")
ROLES = ("joint_state", "imu")
SESSION = SimpleNamespace(target="bench", generation=5, session="token")
STAMPS = (100.003, 100.004)
STATS = dict(_worker_start=21.005, compute_ms=1.345678901234, inference_ms=.1, calls=2**53 + 1, cpu_ms=.91, measurement_setup_ms=.125)
STATE = RobotState(
    "bench", 5, 1, STAMPS[0], IDLE,
    (JointSample("joint0", -.123456789123, .1, 0.), JointSample("joint1", 3., -2., .9)),
    tuple(InputStatus(role, True) for role in ROLES),
    ImuSample((.5, .5, -.5, .5), (.3, 0., -.4), (1., 0., 9.81)),
)


@pytest.mark.parametrize("imu", [False, True])
def test_observation_roundtrip_and_sensor_order(imu):
    roles = ROLES if imu else ROLES[:1]
    stamps = STAMPS[:len(roles)]
    wire = StepWire(list(NAMES), roles, POSITION_PD)
    state = STATE if imu else replace(STATE, inputs=STATE.inputs[:1], imu=None)
    payload = wire.pack_request(21.002, replace(state, joints=state.joints[::-1]), stamps, .002)
    assert len(payload) == wire.request_size == (20 if imu else 9) * 8
    assert wire.unpack_request(payload, SESSION) == (21.002, state, stamps, .002)


@pytest.mark.parametrize("mode", [EFFORT, POSITION_PD])
def test_command_roundtrip_requires_complete_named_targets_and_keeps_binary64(mode):
    wire = StepWire(NAMES, ROLES, mode)
    frame = control(mode=mode, sequence=2**53 + 3, target_id="bench", session="token",
                    generation=5, expires_at=21.041234567891)
    if mode == POSITION_PD:
        frame = replace(frame, targets=(("joint0", pd(.2, 7., .1, .05, .7, -2., 3.)), frame.targets[1]))
    payload = wire.pack_reply(replace(frame, targets=frame.targets[::-1]), {**STATS, "metrics": {"extra": 1}})
    assert len(payload) == wire.reply_size == (10 * 8 if mode == EFFORT else 22 * 8 + len(NAMES))
    assert wire.unpack_reply(payload, SESSION) == (frame, STATS)


def test_pd_clip_flags_follow_negotiated_order_and_reset_on_next_reply():
    wire = StepWire(NAMES, ROLES, POSITION_PD)
    frame = control(target_id="bench", generation=5, session="token")
    reversed_frame = replace(frame, targets=frame.targets[::-1])
    plain = wire.pack_reply(frame, STATS)
    clipped = wire.pack_reply(reversed_frame, dict(STATS, clipped_joints=["joint1"]))
    assert clipped == b"\x00\x01" + plain[2:]
    assert wire.unpack_reply(clipped, SESSION) == (frame, dict(STATS, clipped_joints=("joint1",)))
    assert wire.pack_reply(frame, dict(STATS, clipped_joints=[])) == plain
    assert wire.unpack_reply(plain, SESSION) == (frame, STATS)
    with pytest.raises(AuthorityError, match="clip flags"):
        wire.unpack_reply(b"\x02" + clipped[1:], SESSION)


@pytest.mark.parametrize("mode, names", [
    (EFFORT, ["joint0"]), (POSITION_PD, ["unknown"]), (POSITION_PD, ["joint1", "joint1"]),
])
def test_invalid_clipped_joints(mode, names):
    wire = StepWire(NAMES, ROLES, mode)
    with pytest.raises(AuthorityError, match="clipped joints"):
        wire.pack_reply(control(mode=mode), dict(STATS, clipped_joints=names))


def test_order_changes_are_byte_identical_and_later_steps_leave_snapshots_intact():
    wire = StepWire(NAMES, ROLES, POSITION_PD)
    frame = control(sequence=2**53 + 3, target_id="bench", generation=5, session="token")
    req = wire.pack_request(21., STATE, STAMPS, .002)
    rep = wire.pack_reply(frame, STATS)
    decoded = wire.unpack_request(req, SESSION), wire.unpack_reply(rep, SESSION)
    assert wire.pack_request(21., replace(STATE, joints=STATE.joints[::-1]), STAMPS, .002) == req
    assert wire.pack_reply(replace(frame, targets=frame.targets[::-1]), STATS) == rep

    changed = replace(STATE, joints=(replace(STATE.joints[0], position=.875), STATE.joints[1]))
    assert wire.pack_request(22., changed, STAMPS, .003) != req
    assert wire.pack_reply(replace(frame, sequence=9), STATS) != rep
    assert decoded == ((21., STATE, STAMPS, .002), (frame, STATS))
    assert wire.unpack_request(req, SESSION) == decoded[0]
    assert wire.unpack_reply(rep, SESSION) == decoded[1]
    with pytest.raises(AuthorityError, match="invalid policy observation"):
        wire.pack_request(False, STATE, STAMPS, .002)
    with pytest.raises(AuthorityError, match="invalid numeric policy reply"):
        wire.pack_reply(frame, {**STATS, "cpu_ms": math.nan})


@pytest.mark.parametrize("names,roles,mode", [
    ((), ROLES, EFFORT), (("a", "a"), ROLES, EFFORT), (NAMES, ("imu",), EFFORT),
    (NAMES, ROLES, "botlab"), (NAMES, ("joint_state", "other"), POSITION_PD),
])
def test_invalid_layout(names, roles, mode):
    with pytest.raises(AuthorityError):
        StepWire(names, roles, mode)


@pytest.mark.parametrize("bad", [
    replace(STATE, inputs=(InputStatus("joint_state", False), STATE.inputs[1])),
    replace(STATE, stamp=0.), replace(STATE, imu=None),
    replace(STATE, imu=replace(STATE.imu, angular_velocity=(0., 1.))),
    replace(STATE, imu=replace(STATE.imu, orientation=(0., 0., 0., math.nan))),
    replace(STATE, joints=STATE.joints[1:]), replace(STATE, joints=STATE.joints[:1] * 2),
])
def test_invalid_observation(bad):
    with pytest.raises(AuthorityError):
        StepWire(NAMES, ROLES, POSITION_PD).pack_request(1., bad, STAMPS, .001)


@pytest.mark.parametrize("bad", [
    stop(), control(mode=EFFORT), control(sequence=-1), control(expires_at=math.inf),
    control(targets=(("joint0", pd()), ("joint0", pd()))), control(targets=(("joint0", pd()),)),
    control(targets=(("joint0", pd(kp=True)), ("joint1", pd()))),
    control(targets=(("joint0", pd(tau_ff=math.nan)), ("joint1", pd()))),
])
def test_invalid_command(bad):
    with pytest.raises(AuthorityError):
        StepWire(NAMES, ROLES, POSITION_PD).pack_reply(bad, STATS)


@pytest.mark.parametrize("observation", [True, False])
def test_reject_bad_payloads(observation):
    wire = StepWire(NAMES, ROLES, POSITION_PD)
    unpack = wire.unpack_request if observation else wire.unpack_reply
    payload = wire.pack_request(1., STATE, STAMPS, .001) if observation else wire.pack_reply(control(), STATS)
    for data in (payload[:-1], payload + b"\x00", payload[:-8] + struct.pack("<d", math.inf)):
        with pytest.raises(AuthorityError):
            unpack(data, SESSION)
