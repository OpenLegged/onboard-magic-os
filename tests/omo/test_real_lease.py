"""Board-local pipes and a fictional ownership handoff. No ROS or subprocesses."""
import os
from dataclasses import replace
from types import SimpleNamespace

import pytest

from omo._errors import AuthorityError
from omo.real import live, monitor
from tests.omo.test_authority import BOTH, Clock
from tests.omo.test_real_supervisor import managed as managed
from tests.omo.test_real_supervisor import rig as rig


@pytest.fixture
def pipe(monkeypatch):
    clock = Clock()
    for module in (live, monitor):
        monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=clock))
    reader, writer = os.pipe()
    with os.fdopen(reader, "rb", buffering=0), os.fdopen(writer, "wb", buffering=0) as stream:
        yield live.Lease(reader), SimpleNamespace(stdin=stream), clock


def test_start_requires_parent_pulse_then_last_sent_time_owns_expiry(pipe):
    lease, process, clock = pipe
    with pytest.raises(AuthorityError):
        lease.check()
    monitor.heartbeat(process)
    clock.sleep(1.49)
    lease.check()
    clock.sleep(.02)
    assert not lease()
    monitor.heartbeat(process)
    assert not lease()


def test_queued_updates_cannot_cover_a_gap_or_reopen_a_closed_pipe(pipe):
    lease, process, clock = pipe
    monitor.heartbeat(process)
    clock.sleep(1.6)
    monitor.heartbeat(process)
    assert not lease()


def test_queued_updates_cannot_mask_parent_exit(pipe):
    lease, process, clock = pipe
    monitor.heartbeat(process)
    clock.sleep(.2)
    monitor.heartbeat(process)
    process.stdin.close()
    assert not lease()


def test_lease_accepts_continuous_renewals_buffered_during_handoff(pipe):
    lease, process, clock = pipe
    for _ in range(15):
        monitor.heartbeat(process)
        clock.sleep(.3)
    lease.check()
    lease.cancel()
    assert not lease()


@pytest.mark.parametrize("data", [b"+", monitor.PULSE.pack(float("nan")), monitor.PULSE.pack(1)])
def test_lease_refuses_invalid_and_future_pulses(pipe, data):
    lease, process, _ = pipe
    process.stdin.write(data)
    assert not lease()


def test_lease_expiry_between_start_steps_cancels_the_sequence(managed):
    managed.board.running = set(BOTH)

    def check():
        if BOTH[0] not in managed.board.running:
            raise AuthorityError("lease expired")

    with pytest.raises(AuthorityError, match="lease expired"):
        managed.guard.acquire_and_arm(managed.inspect, managed.consent, check=check)
    assert managed.board.running == {BOTH[1]}
    assert managed.board.calls == [("down", BOTH[0])]


def _fake_port(managed, **status):
    return SimpleNamespace(
        enable=lambda guard: None,
        send=lambda *args: pytest.fail("unexpected command"),
        sample=lambda: (replace(managed.health, **status), None, None),
        stop=lambda frame: True,
        confirm_stop=lambda: (managed.receipt, True),
    )


def test_cancel_observes_new_manual_takeover_before_any_write(managed):
    guard = managed.guard
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=managed.clock.sleep)
    port = _fake_port(managed, takeover=True)
    port.stop = lambda frame: pytest.fail("no write after manual takeover")
    with pytest.raises(AuthorityError, match="manual takeover"):
        live._send_loop(guard, port, lambda: False, lambda item: None)
    assert guard.phase == "fault" and not guard.stop_sent


def test_broken_restore_notice_does_not_prevent_release(managed):
    guard = managed.guard
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=managed.clock.sleep)

    def disconnected(_):
        raise BrokenPipeError

    live._send_loop(guard, _fake_port(managed), lambda: False, disconnected)
    assert guard.released and guard.stop_confirmed and managed.board.running == set(BOTH)


@pytest.mark.parametrize("expired", [False, True])
def test_only_fresh_explicit_stop_marks_user_intent(pipe, expired):
    lease, process, clock = pipe
    monitor.heartbeat(process)
    if expired:
        clock.sleep(2)
    monitor.heartbeat(process, user_stop=True)
    process.stdin.close()
    assert not lease()
    assert lease.user_stop is not expired


def test_marker_without_a_live_session_is_not_a_user_stop(pipe):
    lease, process, _ = pipe
    monitor.heartbeat(process, user_stop=True)
    assert not lease() and not lease.user_stop


@pytest.mark.parametrize("failure", ["lost", "expired", "takeover", "detach"])
def test_position_mode_never_fakes_a_clean_handoff_on_fault(managed, failure):
    guard = managed.guard
    _with_damping(guard)
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=managed.clock.sleep)
    port = _fake_port(managed, takeover=failure == "takeover")
    sample = port.sample

    def observe_after_first_write():
        if guard.sent_sequence is None:
            guard.submit(managed.frame)
            guard.confirm_sent(managed.frame)
            if failure == "expired":
                managed.clock.sleep(.09)
        return sample()

    port.sample = observe_after_first_write
    stop_calls = []

    def emergency(frame):
        stop_calls.append(frame)
        return True

    def detach():
        if failure == "detach":
            raise AuthorityError("detach failed")
        pytest.fail("fault must not complete normal damping")

    port.damp = lambda step: True
    port.detach_writer = detach
    port.stop = emergency
    port.confirm_stop = lambda: (replace(managed.receipt, sequence=stop_calls[-1].sequence,
                                         stamp=managed.clock()), True)

    def alive():
        return False
    alive.user_stop = failure != "lost"
    if failure == "lost":
        live._send_loop(guard, port, alive, lambda _: None)
    else:
        with pytest.raises(AuthorityError):
            live._send_loop(guard, port, alive, lambda _: None)
    assert not guard.damping_sent
    if failure in ("expired", "lost"):
        assert stop_calls and guard.stop_confirmed and guard.released
    else:
        assert not stop_calls and not guard.stop_confirmed and not guard.released
        assert not managed.board.running


def _with_damping(guard):
    from omo.adapter import validate_manifest
    doc = guard.manifest.document
    doc["capabilities"]["command_modes"] = ["position_pd"]
    doc["lifecycle"]["on_stop"].insert(0, dict(action="damping", kd=.5, duration_s=.03))
    guard.manifest = validate_manifest(doc)


@pytest.mark.parametrize("change", [{"kp": 0}, {"dq_des": .1}, {"tau_ff": .1}])
def test_damping_does_not_restrict_policy_to_hold_targets(managed, change):
    guard = managed.guard
    _with_damping(guard)
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=managed.clock.sleep)
    frame = replace(managed.frame, targets=tuple((k, replace(t, **change)) for k, t in managed.frame.targets))
    guard.submit(frame)
    assert guard.pending is frame
