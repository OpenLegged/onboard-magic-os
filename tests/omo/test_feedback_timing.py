"""Independent optional live timers and display-only timing diagnostics."""

from dataclasses import replace
from unittest.mock import Mock

import pytest

from omo.real.control_log import ControlLog
from omo.real.freshness import Freshness, InputTimes
from omo.real.sender import Sender
from omo.real.timing import NO_EXPIRY, command_deadline
from tests.omo.test_live_control import _link, _reply, _request
from tests.omo.test_real_sender import stamp
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import rig as rig


def test_display_separates_ros_measurement_age_from_monotonic_receipt_age():
    metrics = Freshness()
    state = ("/state", 9.99, 99.97, 1)
    imu = ("/imu", 9.9, 99.90, 2)
    first = metrics.report(InputTimes("ros", 100., 10., (state, imu)))
    assert first["clock"] == "ros" and first["frames"] == 1 and first["reused_frames"] == 0
    assert first["inputs"]["/state"] == {"age_ms": 30., "receipt_age_ms": 10., "hz": None}
    assert first["age_ms"] == 100. and first["skew_ms"] == 70.

    # Ten arrivals on the first topic between display frames. A duplicate
    # IMU stamp must retain its original reception time.
    state = ("/state", 10.01, 100., 11)
    duplicate = ("/imu", 10.01, 99.90, 3)
    second = metrics.report(InputTimes("ros", 100.02, 10.02, (state, duplicate)))
    assert second["inputs"]["/state"]["hz"] == 500.
    assert second["inputs"]["/imu"] == {"age_ms": 120., "receipt_age_ms": 120., "hz": None}
    assert second["frames"] == 2 and second["reused_frames"] == 1
    assert second["age_ms"] == second["max_age_ms"] == second["p95_age_ms"] == 120.
    assert second["skew_ms"] == second["max_skew_ms"] == second["p95_skew_ms"] == 100.
    assert second["mean_age_ms"] == 110. and second["mean_skew_ms"] == 85.
    silent = metrics.report(InputTimes("ros", 105., 15., (state, imu)))
    assert silent["reused_frames"] == 2 and silent["age_ms"] == 5100.
    assert all(row["hz"] == 0. for row in silent["inputs"].values())


def test_receipt_clock_single_input_has_no_skew_and_bounded_recent_percentile():
    metrics = Freshness()
    for i in range(300):
        now = 10. + i
        rx = now - (.5 if i < 44 else .01)
        report = metrics.report(InputTimes("receipt", now, now, (("/joints", rx, rx, i),)))
    assert report["clock"] == "receipt" and report["frames"] == 300 and report["reused_frames"] == 0
    assert report["max_age_ms"] == 500. and report["p95_age_ms"] == 10.
    assert report["age_ms"] == report["inputs"]["/joints"]["receipt_age_ms"] == 10.
    assert report["skew_ms"] == report["max_skew_ms"] == report["p95_skew_ms"] == 0.


@pytest.mark.parametrize("timer", [None, "ttl_s", "health_s", "target_timeout_s"])
def test_watchdogs_are_independent_on_worker_wire_and_held_commands(rig, timer):
    guard = rig.guard
    guard.manifest = guard.manifest.for_live("demo")
    timers = {timer: .05} if timer else {}
    guard.manifest.document["protection"]["sender_watchdog"] = timers
    guard.ttl = timers.get("ttl_s")
    guard.health_s = timers.get("health_s")
    sender = Sender(arm(rig), send_checked=Mock(return_value=True), stop=Mock(return_value=True))
    channel = Mock()
    policy = _link(guard, channel)
    policy.log = ControlLog()
    _request(rig, policy, 900)
    assert policy.log.current.age_ms == pytest.approx(880)
    frame = replace(rig.frame, expires_at=command_deadline(guard.clock(), guard.ttl))
    channel.recv.return_value = _reply(policy, frame, rig.clock())
    assert policy.poll(guard) == frame
    assert policy.log.current.budget_ms == (50. if timer == "ttl_s" else None)
    assert (frame.expires_at == NO_EXPIRY) == (timer != "ttl_s")
    sender.tick(recording=rig.report, stamp=stamp(900), frame=frame)
    assert guard.output_deadline == timers.get("target_timeout_s")
    rig.clock.sleep(.08)
    guard.tick()
    if timer == "health_s":
        assert guard.phase == "fault" and "health stale" in guard.reason
    elif timer == "target_timeout_s":
        assert guard.phase == "stopping" and "expired" in guard.reason
    else:
        held = sender.tick(recording=rig.report, stamp=stamp(980))
        assert held.expires_at == command_deadline(guard.clock(), guard.ttl)
        assert guard.phase == "active"
        guard.tick(replace(rig.health, takeover=True))
        assert guard.phase == "fault" and "takeover" in guard.reason
