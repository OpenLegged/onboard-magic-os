"""Loopback management and sender tests. No ROS nodes or actuator access."""

from contextlib import closing
from dataclasses import replace
from unittest.mock import Mock

import pytest
from botlab.command_input import restore_input_snapshot

from omo import _clock as time
from omo._errors import AuthorityError
from omo.real import live, monitor
from omo.real.keyboard import INPUT_TTL, DriveKeys, KeyboardSender
from omo.real.worker import KEYBOARD_STALL_S
from tests.omo.test_live import STREAM
from tests.omo.test_live import local as local
from tests.omo.test_live_control import _link, _reply, _request, _start
from tests.omo.test_manage_ownership import deploy
from tests.omo.test_real_sender import stamp
from tests.omo.test_real_supervisor import managed as managed
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_ros_port import _profile


def test_only_the_running_paired_stream_can_replace_keys_without_renewing_lease(local, monkeypatch):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    args = deploy(page, _profile().document, True)
    args.pop("seconds")
    args.update(stream=STREAM)
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    msg = dict(stream=STREAM, run_id=1, pressed=["KeyW"], seq=1, tick=time.monotonic(), reset=False)
    assert not page.ask("robot.input", **msg)["ok"]
    run = page.ask("start", mode="real", device="demo", confirm_motion=True, **args)["run"]
    assert "keyboard_fd" in launched[-1] and "keyboard_fd" not in run
    msg.update(run_id=run["id"])
    pulse = Mock(wraps=monitor.heartbeat)
    monkeypatch.setattr(monitor, "heartbeat", pulse)
    for changes in (dict(stream="wrong"), dict(run_id=run["id"] + 1)):
        assert not page.ask("robot.input", **{**msg, **changes})["ok"]
    msg.update(tick=time.monotonic())
    assert page.ask("robot.input", **msg)["accepted"]
    assert not page.ask("robot.input", **msg)["accepted"]
    pulse.assert_not_called()
    assert page.ask("robot.alive", stream=STREAM)["ok"]
    pulse.assert_called_once()
    page.disconnect()
    page.connect()
    msg.update(seq=2, tick=time.monotonic())
    assert not page.ask("robot.input", **msg)["ok"]


def test_stale_snapshots_and_reordered_frames_do_not_refresh_a_held_key():
    with closing(KeyboardSender()) as sender:
        msg = dict(pressed=["KeyW"], seq=1, tick=10., reset=False)
        for changes in (dict(tick=9.), dict(tick=11.), dict(tick=float("nan")),
                        dict(reset=True), dict(pressed=["KeyZ"]), dict(seq=True)):
            assert not sender.receive({**msg, **changes}, 10.)
        assert sender.receive(dict(msg, seq=3), 10.)
        assert not sender.receive(dict(msg, seq=2), 10.)
        assert not sender.receive(dict(msg, seq=4), 10. + INPUT_TTL)
        assert sender.receive(dict(msg, seq=5, pressed=[], reset=True), 11.)


def test_latest_keys_keep_focus_loss_edge_and_expire_on_board_clock(monkeypatch):
    config = dict(parameterNames=["target_velocity", "other"],
                  commandBindings={"0": {"increase": "w", "decrease": "KeyS"}, "1": {"increase": "KeyA"}})
    plans = [{"nodes": [dict(type="obs-commands", data=config, id="speed")]}]
    clear = Mock()
    monkeypatch.setattr("botlab.command_input.release_command_node", clear)
    with closing(KeyboardSender()) as sender:
        keys = DriveKeys(sender.reader.fileno(), plans)
        assert keys.report({}, 1.) == (("KeyW", "KeyS"), 1.)

        def pressed(now):
            previous = keys.install(now)
            try:
                return keys._pressed
            finally:
                restore_input_snapshot(previous)

        assert sender.send(["KeyW"], 1.)
        assert pressed(1.) == ("KeyW",)
        assert sender.send([], 1.01, reset=True)
        assert sender.send(["KeyS", "KeyA"], 1.02)
        assert pressed(1.03) == ("KeyS",)
        clear.assert_called_once_with("speed")
        assert sender.send(["KeyW"], 1.01)
        assert pressed(1.04) == ("KeyS",)
        assert pressed(1.02 + INPUT_TTL) == ()
        assert clear.call_count == 2
        assert sender.send(["KeyW"], 2.)
        assert pressed(2. + INPUT_TTL) == ()


def test_reply_timeout_does_not_shorten_accepted_target_lifetime(rig):
    guard, policy, channel = _start(rig, max_age=0, target_timeout=0)
    policy.keyboard = True
    _request(rig, policy)
    rig.clock.sleep(KEYBOARD_STALL_S - .01)
    frame = replace(rig.frame, expires_at=guard.clock() + guard.ttl)
    channel.recv.return_value = _reply(policy, frame, .001)
    assert policy.poll(guard) == frame
    assert guard.target_timeout == 0


def test_sender_stops_on_missing_policy_reply_even_when_both_project_timeouts_are_off(managed, monkeypatch):
    guard, clock = managed.guard, managed.clock
    guard.manifest = guard.manifest.for_live("demo")
    doc = guard.manifest.document
    doc["io"]["rates"]["command_hz"] = 200
    doc["io"]["freshness"]["max_age_s"] = 0
    doc["protection"]["sender_watchdog"]["target_timeout_s"] = 0
    guard.ttl = .04
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=clock.sleep)
    channel, port = Mock(), Mock()
    policy = _link(guard, channel)
    policy.keyboard = True
    policy.process.poll.return_value = None
    first = _reply(policy, replace(managed.frame, expires_at=.04), .001)

    def reply(_size):
        if channel.sendall.call_count == 1:
            return first
        raise BlockingIOError

    def sample():
        return replace(managed.health, stamp=clock()), dict(managed.report, observed=clock()), stamp(24)

    monkeypatch.setattr(live.select, "select", lambda *args: clock.sleep(min(.001, args[-1])))
    monkeypatch.setattr(live.time, "sleep", clock.sleep)
    channel.recv.side_effect = reply
    port.sample.side_effect = sample
    port.send.return_value = True
    port.stop.side_effect = lambda frame: guard.finish_commands(frame, port.detach_writer)
    with pytest.raises(AuthorityError, match="keyboard policy stalled"):
        live._send_loop(guard, port, lambda: clock() < 1., lambda view: None, policy=policy)
    assert clock() == pytest.approx(policy.requested_at + KEYBOARD_STALL_S)
    assert channel.sendall.call_count == 2 and port.send.call_count > 1
    port.stop.assert_called_once()
    port.detach_writer.assert_called_once()
    assert guard.released
