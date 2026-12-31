"""Loopback management and sender tests. No ROS nodes or actuator access."""

from contextlib import closing
from dataclasses import replace
from unittest.mock import Mock

import pytest
from botlab.command_input import restore_input_snapshot

from omo import _clock as time
from omo._errors import AuthorityError, ManifestError
from omo.adapter.manifest import KeyboardTeleop
from omo.real import live, monitor
from omo.real.keyboard import INPUT_TTL, DriveKeys, KeyboardSender
from omo.real.worker import KEYBOARD_STALL_S
from tests.omo import test_live
from tests.omo.support import _profile
from tests.omo.test_authority_lifecycle import deploy
from tests.omo.test_live import STREAM
from tests.omo.test_live import local as local
from tests.omo.test_live_control import _link, _reply, _request, _start
from tests.omo.test_real_sender import stamp
from tests.omo.test_real_supervisor import managed as managed
from tests.omo.test_real_supervisor import rig as rig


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


def test_keeper_accepts_only_the_project_keys_reported_for_this_run(local, monkeypatch):
    page, _ = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    monkeypatch.setattr(test_live, "DRIVE", test_live.DRIVE.replace(
        "joints={}", 'joints={}, telemetry=dict(drive_keys=["KeyI", "KeyX"])'))
    profile = _profile().document
    profile["teleop"] = {"keyboard": {"axes": ["speed"], "actions": ["KeyX"]}}
    args = deploy(page, profile, True)
    args.pop("seconds")
    assert page.ask("robot.observe", stream=STREAM, **args)["ok"]
    page.hear("robot.sample")
    run = page.ask("start", stream=STREAM, mode="real", device="demo", confirm_motion=True, **args)["run"]
    while "command" not in page.hear("robot.sample")["sample"]:
        pass

    def send(seq, *keys):
        return page.ask("robot.input", stream=STREAM, run_id=run["id"], seq=seq, tick=time.monotonic(),
                        pressed=list(keys), reset=False)["accepted"]

    assert send(1, "KeyI", "KeyX")
    assert not send(2, "KeyI", "KeyR")
    assert not send(3, "KeyW")
    assert send(4)
    assert not page.ask("reset", run_id=run["id"], **args)["ok"]
    assert send(5, "KeyX")


def _plans(*configs):
    return [{"nodes": [dict(type="obs-commands", data=data, id=str(i)) for i, data in enumerate(configs)]}]


def test_permissions_replace_defaults_and_exclude_simulation_reset():
    plans = _plans(dict(parameterNames=["speed", "target_velocity"], commandBindings={
        "0": {"increase": "i", "decrease": "KeyK"}, "1": {"increase": "KeyW"},
    }), dict(commandMappings=[{"key": "x"}, {"key": "KeyR"}, {"button": "A"}]))
    assert DriveKeys(None, plans).keys == ("KeyW",)
    assert DriveKeys(None, plans, KeyboardTeleop()).keys == ()
    assert DriveKeys(None, plans, KeyboardTeleop(axes=("speed",))).keys == ("KeyI", "KeyK")
    assert DriveKeys(None, plans, KeyboardTeleop(actions=("KeyX",))).keys == ("KeyX",)
    with pytest.raises(ManifestError, match="respawn"):
        DriveKeys(None, plans, KeyboardTeleop(actions=("KeyR",)), respawn="KeyR")
    with pytest.raises(ManifestError, match="teleop.keyboard.axes"):
        DriveKeys(None, plans, KeyboardTeleop(axes=("typo",)))
    with pytest.raises(ManifestError, match="teleop.keyboard.actions"):
        DriveKeys(None, plans, KeyboardTeleop(actions=("KeyW",)))


@pytest.mark.parametrize("other", [
    dict(commandBindings={"height": {"increase": "KeyI"}}),
    dict(commandMappings=[{"key": "KeyI"}]),
    dict(commandMappings=[{"keys": ["KeyI", "KeyX"]}]),
])
def test_project_cannot_drive_an_omitted_binding_through_shared_keys(other):
    plans = _plans(dict(commandBindings={"speed": {"increase": "KeyI"}}),
                   dict(commandMappings=[{"key": "KeyX"}]), other)
    with pytest.raises(ManifestError, match="unauthorized"):
        DriveKeys(None, plans, KeyboardTeleop(("speed",), ("KeyX",)))


def test_explicit_keys_are_run_scoped_and_not_limited_to_the_old_bit_mask():
    codes = tuple("Key" + letter for letter in "ABCDEFGHIJKLMNOPQRSTUVXYZ")
    permission = KeyboardTeleop(actions=codes)
    plans = _plans(dict(commandMappings=[{"key": code} for code in codes]))
    msg = dict(pressed=["KeyZ"], seq=1, tick=10., reset=False)
    with closing(KeyboardSender(permission)) as sender:
        keys = DriveKeys(sender.reader.fileno(), plans, permission)
        sender.bind(keys.report({"startup_phase": 2}, 9.)[0])
        assert not sender.receive(msg, 10.)
        sender.bind(keys.report({}, 10.)[0])
        sender.bind(["KeyW"])
        assert sender.receive(msg, 10.)
        previous = keys.install(10.)
        try:
            assert keys._pressed == ("KeyZ",)
        finally:
            restore_input_snapshot(previous)
    with closing(KeyboardSender(KeyboardTeleop())) as disabled:
        assert not disabled.awaiting_keys
        assert not disabled.receive(dict(msg, pressed=["KeyW"]), 10.)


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
    guard, policy, channel = _start(rig, target_timeout=None)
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
    doc["protection"]["sender_watchdog"].pop("target_timeout_s", None)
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
