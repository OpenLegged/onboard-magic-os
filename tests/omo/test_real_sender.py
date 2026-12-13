"""Two independent clocks and in-memory ports on the fictional arm."""

from dataclasses import replace
from unittest.mock import Mock

import pytest

from omo._errors import AdapterError, AuthorityError
from omo.adapter import validate_manifest
from omo.contract import EFFORT, POSITION_PD, STOP
from omo.real.sender import Sender, latest_sample
from tests.omo.conftest import control, pd
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import rig as rig


def stamp(ms):
    return {"sec": 100, "nanosec": ms * 1_000_000}


@pytest.fixture
def bench(rig):
    rig.doc = rig.guard.manifest.document
    io = rig.doc["io"]
    io["rates"]["command_hz"] = 100
    io["joint_command"].update(
        fields={"stamp": "header.stamp", "sequence": "header.sequence", "name": "name",
                "position": "q", "velocity": "dq", "effort": "tau", "kp": "kp", "kd": "kd"},
        units={"position": "rad", "velocity": "rad/s", "effort": "Nm",
               "kp": "Nm/rad", "kd": "Nm/(rad/s)"},
    )
    rig.send = Mock(return_value=True)
    rig.halt = Mock(return_value=True)
    rig.first = {**rig.report, "samples": rig.report["samples"][:1]}
    return rig


def start(bench):
    bench.guard.manifest = validate_manifest(bench.doc)
    return Sender(arm(bench), send=bench.send, stop=bench.halt)


def test_sender_does_not_arm_or_infer_ports_or_command_rate(bench):
    with pytest.raises(AuthorityError, match="armed"):
        Sender(bench.guard, send=bench.send, stop=bench.halt)
    assert bench.guard.phase == "disabled"
    del bench.doc["io"]["rates"]["command_hz"]
    with pytest.raises(AdapterError, match="command_hz"):
        start(bench)
    with pytest.raises(AdapterError, match="port"):
        Sender(bench.guard, send=bench.send, stop=None)
    bench.send.assert_not_called()
    bench.halt.assert_not_called()


def test_latest_sample_reports_the_older_sensor_age_on_the_ros_clock(bench):
    latest = bench.report["samples"][-1]
    latest["imu"]["header"]["stamp"] = stamp(16)
    state, raw, stamps, age = latest_sample(bench.guard.manifest, "demo", bench.report, stamp(46))
    assert raw == latest["joint_state"]
    assert stamps == pytest.approx((100.020, 100.016))
    assert state.stamp == stamps[0] and age == pytest.approx(0.030)


def test_held_frame_uses_current_vendor_order_and_independent_send_sequence(bench):
    sender = start(bench)
    bench.frame = control(target_id="demo", expires_at=0.08, mode=EFFORT)
    assert sender.period_s == 0.01
    assert sender.tick(bench.health) is None
    first = sender.tick(recording=bench.first, stamp=stamp(4), frame=bench.frame)
    assert first == bench.frame
    bench.send.assert_called_once_with(first, {
        "header": {"stamp": stamp(4), "sequence": 1}, "name": ["B", "A"], "tau": [1.2, 0.7],
    })
    assert sender.tick() is None
    bench.clock.sleep(sender.period_s)
    second = sender.tick(recording=bench.report, stamp=stamp(24))
    assert second == replace(first, sequence=2)
    assert bench.send.call_args.args == (second, {
        "header": {"stamp": stamp(24), "sequence": 2}, "name": ["A", "B"], "tau": [0.7, 1.2],
    })
    bench.clock.sleep(sender.period_s)
    policy = replace(bench.frame, sequence=2, expires_at=0.1)
    third = sender.tick(recording=bench.report, stamp=stamp(34), frame=policy)
    assert third == replace(policy, sequence=3)
    assert bench.guard.sent_sequence == 3


def test_command_ticks_tolerate_jitter_without_catching_up_missed_writes(bench):
    sender = start(bench)
    sender.tick(recording=bench.report, stamp=stamp(24), frame=bench.frame)
    for tick, ms in enumerate((11, 20, 65), 2):
        bench.clock.now = ms / 1000
        assert sender.tick(recording=bench.report, stamp=stamp(24 + ms)).sequence == tick
        assert sender.tick() is None
    assert bench.send.call_count == 4


def test_recheck_current_torque_and_position_without_advancing_policy(bench):
    joints = bench.doc["joints"]["canonical_order"]
    bench.doc["conditioning"] = {
        "torque_speed": {j: {"max_effort": 5, "rated_speed": 2, "no_load_speed": 6} for j in joints},
        "position_policy": "clamp",
        "transition": {"duration_s": 1, "from": "measured", "nominal_positions": dict.fromkeys(joints, 1)},
        "gravity_guard": {"reference": "policy.csv", "threshold_deg": 30, "count_threshold": 1},
    }
    bench.doc["limits"]["position"]["joint1"] = [-0.4, 0.4]
    bench.doc["limits"]["slew"] = dict.fromkeys(joints, 100)
    frame = replace(bench.frame, mode=POSITION_PD, targets=(
        ("joint0", pd(0.4, kd=0)), ("joint1", pd(0.5, kd=0)),
    ))
    sender = start(bench)
    first = sender.tick(recording=bench.first, stamp=stamp(4), frame=frame)
    assert [t.q_des for _, t in first.targets] == [0.4, 0.4]
    bench.clock.sleep(sender.period_s)
    second = bench.report["samples"][-1]
    second["joint_state"]["velocity"][0] = 6
    held = sender.tick(recording=bench.report, stamp=stamp(24))
    assert held.targets[0][1].q_des == pytest.approx(0.102)
    assert bench.send.call_args.args[1]["q"] == pytest.approx([0.202, -0.4])
    bench.clock.sleep(sender.period_s)
    second["joint_state"]["velocity"][0] = 0
    second["joint_state"]["header"]["stamp"] = stamp(30)
    second["imu"]["header"]["stamp"] = stamp(31)
    second["received_s"] = 100.032
    last = sender.tick(recording=bench.report, stamp=stamp(34))
    assert last.targets == first.targets
    assert last.expires_at == frame.expires_at
    assert set(bench.doc["conditioning"]) == {"torque_speed", "position_policy", "transition", "gravity_guard"}


def test_expiry_ends_session_until_separate_stop_evidence(bench):
    sender = start(bench)
    sender.tick(recording=bench.report, stamp=stamp(24), frame=bench.frame)
    bench.clock.sleep(0.06)
    held = sender.tick(recording=bench.report, stamp=stamp(84))
    assert held.expires_at == bench.frame.expires_at
    bench.clock.sleep(0.02)
    stop = sender.tick(bench.health)
    assert stop.kind == STOP and stop.sequence == held.sequence
    bench.halt.assert_called_once_with(stop)
    assert bench.guard.stop_sent and not bench.guard.stop_confirmed
    assert sender.tick(frame=replace(bench.frame, sequence=3, expires_at=0.15)) is None
    assert bench.send.call_count == 2
    with pytest.raises(AuthorityError, match="does not answer"):
        bench.guard.confirm_stop(bench.receipt, device_stopped=True)
    receipt = replace(bench.receipt, sequence=stop.sequence, stamp=bench.clock())
    bench.guard.confirm_stop(receipt, device_stopped=True)
    assert bench.guard.phase == "releasing" and not bench.guard.released


@pytest.mark.parametrize("change", [
    {"target_id": "wrong"}, {"session": "other"}, {"generation": 2},
    {"expires_at": 10}, {"expires_at": 0}, {"sequence": False},
])
def test_invalid_policy_never_rebound_or_written(bench, change):
    sender = start(bench)
    with pytest.raises(AuthorityError):
        sender.tick(recording=bench.report, stamp=stamp(24), frame=replace(bench.frame, **change))
    bench.send.assert_not_called()
    bench.halt.assert_called_once()
    assert bench.guard.phase == "stopping"


@pytest.mark.parametrize("change", [{"target_id": "wrong"}, {"session": "other"}, {"generation": 2}])
def test_early_foreign_policy_cannot_replace_held_command(bench, change):
    sender = start(bench)
    sender.tick(recording=bench.report, stamp=stamp(24), frame=bench.frame)
    bench.clock.sleep(sender.period_s / 2)
    with pytest.raises(AuthorityError, match="mismatch"):
        sender.tick(frame=replace(bench.frame, sequence=2, **change))
    bench.clock.sleep(sender.period_s)
    assert sender.tick(recording=bench.report, stamp=stamp(40)) is None
    assert bench.send.call_count == 1
    bench.halt.assert_called_once()


def test_duplicate_policy_cannot_renew_the_held_frame(bench):
    sender = start(bench)
    sender.tick(recording=bench.report, stamp=stamp(24), frame=bench.frame)
    bench.clock.sleep(0.02)
    with pytest.raises(AuthorityError, match="old policy"):
        sender.tick(recording=bench.report, stamp=stamp(44), frame=replace(bench.frame, expires_at=0.11))
    assert bench.send.call_count == 1
    bench.halt.assert_called_once()


@pytest.mark.parametrize("bad", ["stale_joint", "stale_imu", "future", "identity", "invalid", "rollback"])
def test_retransmission_checks_current_age_of_both_inputs_and_mapping(bench, bad):
    sender = start(bench)
    sender.tick(recording=bench.report, stamp=stamp(24), frame=bench.frame)
    bench.clock.sleep(0.01)
    sample = bench.report["samples"][-1]
    recording, now = bench.report, stamp(34)
    if bad == "stale_joint":
        now = stamp(121)
    elif bad == "stale_imu":
        sample["imu"]["header"]["stamp"] = stamp(16)
        now = stamp(118)
    elif bad == "future":
        now = stamp(23)
    elif bad == "identity":
        recording = {**recording, "device_id": "other"}
    elif bad == "invalid":
        sample["joint_state"]["position"][0] = float("nan")
    elif bad == "rollback":
        recording = bench.first
    with pytest.raises(AdapterError):
        sender.tick(recording=recording, stamp=now)
    assert bench.send.call_count == 1
    bench.halt.assert_called_once()


def test_encoding_cannot_outlive_the_measurement(bench, monkeypatch):
    from omo.real import sender

    encode = sender.encode_command

    def delayed(*args, **kwargs):
        bench.clock.sleep(0.01)
        return encode(*args, **kwargs)

    monkeypatch.setattr(sender, "encode_command", delayed)
    with pytest.raises(AdapterError, match="expired before send"):
        start(bench).tick(recording=bench.report, stamp=stamp(115), frame=bench.frame)
    bench.send.assert_not_called()
    bench.halt.assert_called_once()


@pytest.mark.parametrize("bad", ["encode", "error", "unconfirmed", "late"])
def test_no_confirmation_on_failed_command_and_no_retry(bench, bad):
    if bad == "encode":
        bench.doc["io"]["joint_command"]["fields"]["name"] = "tau"
    elif bad == "error":
        bench.send.side_effect = OSError("port unavailable")
    elif bad == "unconfirmed":
        bench.send.return_value = 1
    elif bad == "late":
        def slow(*args):
            bench.clock.sleep(bench.frame.expires_at)
            return True

        bench.send.side_effect = slow
    sender = start(bench)
    with pytest.raises((AdapterError, AuthorityError, OSError)):
        sender.tick(recording=bench.report, stamp=stamp(24), frame=bench.frame)
    assert bench.guard.sent_sequence is None and bench.guard.stop_sent
    assert sender.tick() is None
    bench.halt.assert_called_once()
    assert bench.send.call_count == (0 if bad == "encode" else 1)


def test_lost_authority_blocks_even_stop_writes(bench):
    sender = start(bench)
    assert sender.tick(replace(bench.health, takeover=True), frame=bench.frame) is None
    assert bench.guard.phase == "fault"
    bench.send.assert_not_called()
    bench.halt.assert_not_called()


def test_stop_port_failure_ends_the_session_without_retry(bench):
    bench.halt.return_value = False
    sender = start(bench)
    with pytest.raises(AuthorityError, match="stop write"):
        sender.tick(frame=bench.stop)
    assert bench.guard.phase == "fault" and not bench.guard.stop_sent
    assert sender.tick(frame=bench.frame) is None
    bench.send.assert_not_called()
    bench.halt.assert_called_once_with(bench.stop)


@pytest.mark.parametrize(("mode", "first_effort", "next_effort"), [
    (None, [-0.5, 0.25], [0.25, -0.5]),
    ("feedforward", [-0.5, 0.25], [0.25, -0.5]),
    ("zero", [0, 0], [0, 0]),
])
def test_position_pd_effort_on_each_command_tick(bench, mode, first_effort, next_effort):
    if mode is None:
        bench.doc["io"]["joint_command"].pop("effort_mode", None)
    else:
        bench.doc["io"]["joint_command"]["effort_mode"] = mode
    frame = replace(bench.frame, targets=(
        ("joint0", pd(0.2, dq_des=0.3, tau_ff=0.25)),
        ("joint1", pd(0.4, kp=20, kd=0.8, dq_des=-0.2, tau_ff=0.5)),
    ))
    sender = start(bench)
    first = sender.tick(recording=bench.first, stamp=stamp(4), frame=frame)
    values = bench.send.call_args.args[1]
    # A has +0.1 rad zero offset. B has reversed joint direction.
    assert values["name"] == ["B", "A"]
    assert values["tau"] == pytest.approx(first_effort)
    assert values["q"] == pytest.approx([-0.4, 0.3])
    assert values["dq"] == pytest.approx([0.2, 0.3])
    assert values["kp"] == [20, 10] and values["kd"] == [0.8, 0.5]

    # No new policy frame. Both the vendor order and the measured state change.
    latest = bench.report["samples"][-1]["joint_state"]
    latest["position"] = [0.202, -0.25]
    latest["velocity"] = [0.2, 0.3]
    bench.clock.sleep(sender.period_s)
    held = sender.tick(recording=bench.report, stamp=stamp(24))
    assert held == replace(first, sequence=2)
    assert held.expires_at == frame.expires_at
    values = bench.send.call_args.args[1]
    assert values["name"] == ["A", "B"]
    assert values["tau"] == pytest.approx(next_effort)
    bench.clock.now = frame.expires_at
    assert sender.tick(recording=bench.report, stamp=stamp(94)).kind == STOP
    assert bench.send.call_count == 2
    bench.halt.assert_called_once()


@pytest.mark.parametrize("mode", ["zero", "feedforward"])
@pytest.mark.parametrize("bad", ["stale", "invalid_velocity", "missing_joint"])
def test_held_pd_command_stops_on_bad_feedback(bench, mode, bad):
    bench.doc["io"]["joint_command"]["effort_mode"] = mode
    sender = start(bench)
    sender.tick(recording=bench.first, stamp=stamp(4), frame=bench.frame)
    bench.clock.sleep(sender.period_s)
    latest = bench.report["samples"][-1]["joint_state"]
    if bad == "invalid_velocity":
        latest["velocity"][0] = float("nan")
    elif bad == "missing_joint":
        latest["name"].pop()
    with pytest.raises(AdapterError):
        sender.tick(recording=bench.report, stamp=stamp(121 if bad == "stale" else 24))
    assert bench.send.call_count == 1
    bench.halt.assert_called_once()
    assert bench.guard.stop_sent and not bench.guard.stop_confirmed


@pytest.mark.parametrize("mode", ["zero", "feedforward"])
def test_position_pd_effort_mode_leaves_direct_effort_unchanged(bench, mode):
    bench.doc["io"]["joint_command"]["effort_mode"] = mode
    sender = start(bench)
    frame = control(target_id="demo", expires_at=0.08, mode=EFFORT)
    sender.tick(recording=bench.first, stamp=stamp(4), frame=frame)
    assert bench.send.call_args.args[1]["tau"] == pytest.approx([1.2, 0.7])


@pytest.mark.parametrize(("mode", "effort", "q_des"), [("zero", 0, 0.102), ("feedforward", 1, 0.002)])
def test_held_pd_target_at_no_load_speed_offsets_only_transmitted_effort(bench, mode, effort, q_des):
    bench.doc["io"]["joint_command"]["effort_mode"] = mode
    joints = bench.doc["joints"]["canonical_order"]
    bench.doc["limits"]["slew"] = dict.fromkeys(joints, 100)
    bench.doc["conditioning"] = {
        "torque_speed": {j: {"max_effort": 5, "rated_speed": 2, "no_load_speed": 4} for j in joints},
    }
    frame = replace(bench.frame, targets=(
        ("joint0", pd(0.4, kd=0, tau_ff=1)), ("joint1", pd(0.3, kd=0)),
    ))
    sender = start(bench)
    sender.tick(recording=bench.first, stamp=stamp(4), frame=frame)
    assert bench.send.call_args.args[1]["tau"] == pytest.approx([0, effort])
    bench.clock.sleep(sender.period_s)
    bench.report["samples"][-1]["joint_state"]["velocity"][0] = 4
    held = sender.tick(recording=bench.report, stamp=stamp(24))
    # At 4 rad/s, joint0 has no motoring torque left. Kp = 10, measured q = 0.102.
    assert dict(held.targets)["joint0"].q_des == pytest.approx(q_des)
    values = bench.send.call_args.args[1]
    assert values["q"] == pytest.approx([q_des + 0.1, -0.3])
    assert values["tau"] == pytest.approx([effort, 0])
