"""Exercise the sender interlocks using only a fictional board and a controllable clock."""

from dataclasses import replace
from io import BytesIO
from queue import Empty, Queue
from types import SimpleNamespace

import pytest

from omo import authority
from omo._errors import AuthorityError
from omo.adapter import load_manifest
from omo.adapter.manifest import _validate_profile, read_yaml
from omo.contract import CONTROL, STOP, Receipt
from omo.real import describe, inspect_graph
from omo.real.supervisor import Health, MotionConsent, Supervisor
from tests.omo.conftest import EXAMPLE, complete_document, control, direct_document, stop
from tests.omo.test_authority import BOTH, Board, Clock, give_back, take
from tests.omo.test_real_graph import Graph


@pytest.fixture
def rig():
    doc = direct_document()
    base = complete_document()
    for key in ("lifecycle", "behaviors", "protection", "selfcheck"):
        doc[key] = base[key]
    doc["robot"]["model_asset"] = base["robot"]["model_asset"]
    doc["limits"]["slew"] = {"joint0": 1, "joint1": 1}
    manifest = _validate_profile(doc)
    report = describe(manifest)
    inspect_graph(Graph(), report)
    report.update(read_yaml(EXAMPLE / "recording.json"), action="inspect", calibration_version=manifest.calibration["version"],
                  captured_at=0.0)
    board, clock = Board(running=BOTH), Clock()
    seat = take(board, manifest.lifecycle, clock)
    guard = Supervisor(manifest, "demo", 1, "s1", ttl_s=0.1, health_s=0.5, confirmation_s=0.2,
                       clock=clock)
    health = Health(clock(), 0, False, True, True, True)
    consent = MotionConsent("demo", 1)
    return SimpleNamespace(
        guard=guard, clock=clock, board=board, seat=seat, report=report,
        health=health, consent=consent, frame=control(target_id="demo", expires_at=0.08),
        stop=stop(target_id="demo"), receipt=Receipt(True, 0, None, 0.0, "demo", 1, "s1", STOP),
    )


def arm(rig):
    rig.guard.arm(rig.report, rig.seat, rig.health, rig.consent)
    return rig.guard


@pytest.fixture
def managed(rig, monkeypatch):
    rig.board = Board(running={BOTH[1]})
    rig.lock = BytesIO()
    monkeypatch.setattr(authority, "device_lock", lambda: rig.lock)

    def run(argv, timeout):
        assert not rig.lock.closed
        return rig.board.runner(argv, timeout)

    monkeypatch.setattr(authority, "run_command", run)

    def inspect():
        assert not rig.board.running and rig.board.calls == [("down", name) for name in BOTH]
        return rig.report, rig.health

    rig.inspect = inspect
    return rig


@pytest.mark.parametrize("invalid", ["unverified", "pending", "target", "protection", "slew"])
def test_managed_handoff_preflights_before_any_command(managed, invalid):
    guard, confirmation = managed.guard, managed.consent
    if invalid == "unverified":
        confirmation = None
    elif invalid == "pending":
        guard.manifest = replace(guard.manifest, pending=("calibration",))
    elif invalid == "target":
        guard.target = "another"
    elif invalid == "protection":
        guard.manifest.document["protection"]["sender_watchdog"]["verified"] = False
    else:
        guard.manifest.document["limits"]["slew"]["joint1"] = 0
    with pytest.raises(AuthorityError):
        guard.acquire_and_arm(managed.inspect, confirmation)
    assert guard.phase == "disabled" and managed.board.calls == []


def test_managed_handoff_pins_commands_and_restores_only_after_confirmed_stop(managed):
    guard, board = managed.guard, managed.board
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=managed.clock.sleep)
    assert guard.phase == "armed" and not managed.lock.closed
    # Mutating the source document cannot redirect the restoration command.
    guard.manifest.document["lifecycle"]["on_stop"][0]["command"] = ["unexpected"]
    guard.submit(managed.stop)
    guard.confirm_sent(managed.stop)
    assert not board.running and not managed.lock.closed
    guard.confirm_stop(managed.receipt, device_stopped=True)
    assert guard.phase == "released" and guard.released and managed.lock.closed
    assert board.running == set(BOTH)
    assert board.calls == [("down", BOTH[0]), ("down", BOTH[1]), ("up", BOTH[1]), ("up", BOTH[0])]
    with pytest.raises(AuthorityError):
        guard.confirm_stop(managed.receipt, device_stopped=True)


@pytest.mark.parametrize("bad", ["graph", "cached", "callback", "command"])
def test_managed_handoff_rolls_back_failed_arming_under_lock(managed, bad):
    if bad == "graph":
        managed.report["graph_checked"] = False
    elif bad == "cached":
        managed.clock.sleep(0.01)
    elif bad == "callback":
        def unavailable():
            raise OSError("inspection unavailable")

        managed.inspect = unavailable
    else:
        managed.board.fail[("down", BOTH[1])] = 1
    with pytest.raises(OSError if bad == "callback" else AuthorityError):
        managed.guard.acquire_and_arm(managed.inspect, managed.consent)
    assert managed.guard.phase == "disabled" and managed.lock.closed
    assert managed.board.running == ({BOTH[1]} if bad == "command" else set(BOTH))


def test_failed_rollback_reports_the_writer(managed):
    managed.report["graph_checked"] = False
    managed.board.fail[("up", BOTH[1])] = 1
    with pytest.raises(AuthorityError, match=r"on_stop\[0\]"):
        managed.guard.acquire_and_arm(managed.inspect, managed.consent)
    assert managed.guard.phase == "fault" and managed.lock.closed


@pytest.mark.parametrize("device_stopped", [True, False])
def test_managed_fault_does_not_claim_release(managed, device_stopped):
    guard, board = managed.guard, managed.board
    guard.acquire_and_arm(managed.inspect, managed.consent, runner=board.runner)
    guard.submit(managed.stop)
    guard.confirm_sent(managed.stop)
    board.fail[("up", BOTH[1])] = 1
    guard.confirm_stop(managed.receipt, device_stopped=device_stopped)
    assert guard.phase == "fault" and not guard.released
    assert guard.stop_confirmed == device_stopped == managed.lock.closed
    assert (("up", BOTH[1]) in board.calls) == device_stopped


def test_motion_confirmation_defaults_closed(rig):
    with pytest.raises(AuthorityError, match="confirmation"):
        rig.guard.arm(rig.report, rig.seat, rig.health)
    assert rig.guard.phase == "disabled"
    assert rig.guard.pending is None
    assert rig.seat.session is None


@pytest.mark.parametrize("wrong", [True, MotionConsent("other", 1), MotionConsent("demo", 2),
                                   MotionConsent("demo", True)])
def test_motion_confirmation_is_bound_to_the_target_and_generation(rig, wrong):
    rig.consent = wrong
    with pytest.raises(AuthorityError, match="confirmation"):
        arm(rig)


@pytest.mark.parametrize("bad", [
    "authority", "graph", "source", "profile", "protection", "other",
    "pending_calibration", "calibration_version",
])
def test_unknown_authority_failed_inspection_or_incomplete_profile_do_not_arm(rig, bad):
    if bad == "authority":
        rig.seat = None
    if bad == "graph":
        rig.report["graph_checked"] = False
    if bad == "source":
        rig.report["action"] = "replay"
    if bad == "profile":
        rig.guard.manifest = load_manifest(EXAMPLE)
    if bad == "pending_calibration":
        doc = rig.guard.manifest.document
        doc["calibration"] = None
        rig.guard.manifest = _validate_profile(doc)
    if bad == "calibration_version":
        rig.report["calibration_version"] = "another"
    if bad == "protection":
        rig.guard.manifest.document["protection"]["sender_watchdog"]["verified"] = False
    if bad == "other":
        rig.health = replace(rig.health, other_writers=None)
    with pytest.raises(AuthorityError):
        arm(rig)
    assert rig.guard.phase == "disabled"
    assert rig.guard.pending is None


def test_sent_stop_and_restore_have_separate_confirmations(rig):
    guard = arm(rig)
    guard.submit(rig.frame)
    assert guard.phase == "armed" and guard.sent_sequence is None
    guard.confirm_sent(rig.frame)
    assert guard.phase == "active" and guard.sent_sequence == 1
    guard.submit(rig.stop)
    assert guard.phase == "stopping" and not guard.stop_sent
    with pytest.raises(AuthorityError, match="no stop sent"):
        guard.confirm_stop(rig.receipt, device_stopped=True)
    guard.confirm_sent(rig.stop)
    assert guard.stop_sent and not guard.stop_confirmed
    with pytest.raises(AuthorityError, match="does not answer"):
        guard.confirm_stop(replace(rig.receipt, kind=CONTROL), device_stopped=True)
    with pytest.raises(AuthorityError, match="before confirmed stop"):
        give_back(rig.board, guard.manifest.lifecycle, rig.seat, rig.clock)
    guard.confirm_stop(rig.receipt, device_stopped=True)
    assert guard.stop_confirmed and not guard.released
    give_back(rig.board, guard.manifest.lifecycle, rig.seat, rig.clock)
    guard.confirm_release(ownership_returned=True)
    assert guard.phase == "released" and guard.released
    with pytest.raises(AuthorityError, match="released"):
        guard.submit(rig.frame)


def test_approval_without_confirmation_is_not_a_send(rig):
    guard = arm(rig)
    guard.submit(rig.frame)
    rig.clock.sleep(0.08)
    with pytest.raises(AuthorityError):
        guard.confirm_sent(rig.frame)
    assert guard.phase == "stopping" and guard.pending.kind == STOP
    assert guard.sent_sequence is None and not guard.stop_sent


@pytest.mark.parametrize("event", [
    {"takeover": True}, {"device_ok": False}, {"other_writers": 1},
    {"other_writers": None}, {"stamp": 2.0}, {"stamp": float("nan")},
])
def test_unproven_owner_or_device_faults_without_another_write(rig, event):
    guard = arm(rig)
    guard.submit(rig.frame)
    guard.tick(replace(rig.health, **event))
    assert guard.phase == "fault" and guard.pending is None
    assert not guard.stop_confirmed and not guard.released


@pytest.mark.parametrize("change", [{"control_connected": False}, {"inputs_fresh": None}])
def test_control_link_or_feedback_loss_requests_stop(rig, change):
    guard = arm(rig)
    guard.submit(rig.frame)
    guard.confirm_sent(rig.frame)
    guard.tick(replace(rig.health, **change))
    assert guard.phase == "stopping" and guard.pending.kind == STOP
    assert not guard.stop_sent and not guard.stop_confirmed
    rig.clock.sleep(0.21)
    guard.tick()
    assert guard.phase == "fault" and not guard.released


def test_silent_worker_cannot_prevent_local_expiry_or_renew_by_duplicate(rig):
    guard = arm(rig)
    mailbox = Queue()
    mailbox.put(rig.frame)
    guard.wait_for_request(mailbox)
    guard.confirm_sent(rig.frame)
    rig.clock.sleep(0.04)
    with pytest.raises(AuthorityError, match="old sequence"):
        guard.submit(replace(rig.frame, expires_at=0.12))

    class SilentWorker:
        def get(self, timeout):
            rig.clock.sleep(timeout)
            raise Empty

    guard.wait_for_request(SilentWorker())
    assert rig.clock() == pytest.approx(0.08)
    assert guard.reason == "command expired" and guard.pending.kind == STOP


def test_sender_caps_controller_lifetime(rig):
    guard = arm(rig)
    with pytest.raises(AuthorityError, match="lifetime"):
        guard.submit(replace(rig.frame, expires_at=100))
    assert guard.pending is None


def test_transport_receipt_alone_does_not_prove_physical_stop(rig):
    guard = arm(rig)
    guard.submit(rig.stop)
    guard.confirm_sent(rig.stop)
    guard.confirm_stop(rig.receipt, device_stopped=False)
    assert guard.phase == "fault" and not guard.stop_confirmed


def test_failed_writer_restoration_does_not_report_release(rig):
    guard = arm(rig)
    guard.submit(rig.stop)
    guard.confirm_sent(rig.stop)
    guard.confirm_stop(rig.receipt, device_stopped=True)
    rig.board.fail[("up", "policy_runtime")] = 1
    give_back(rig.board, guard.manifest.lifecycle, rig.seat, rig.clock)
    guard.confirm_release(ownership_returned=True)
    assert guard.phase == "fault" and guard.stop_confirmed and not guard.released


def test_cached_inspection_cannot_arm_a_new_session(rig):
    rig.clock.sleep(0.6)
    rig.health = replace(rig.health, stamp=rig.clock())
    with pytest.raises(AuthorityError, match="stale or undated"):
        arm(rig)


@pytest.mark.parametrize("omit", [True, False])
def test_optional_slew_does_not_disable_other_target_checks(rig, omit):
    doc = rig.guard.manifest.document
    if omit:
        del doc["limits"]["slew"]
    else:
        doc["limits"]["slew"] = None
    rig.guard.manifest = _validate_profile(doc)
    guard = arm(rig)
    guard.submit(rig.frame)
    guard.confirm_sent(rig.frame)
    rig.clock.sleep(0.002)
    targets = tuple((name, replace(value, q_des=0.1)) for name, value in rig.frame.targets)
    update = replace(rig.frame, sequence=2, targets=targets)
    guard.submit(update)
    guard.confirm_sent(update)
    invalid = tuple((name, replace(value, q_des=100)) for name, value in targets)
    with pytest.raises(AuthorityError, match="joint"):
        guard.submit(replace(update, sequence=3, targets=invalid))
    assert guard.pending is None


@pytest.mark.parametrize("slew", [
    {}, {"joint0": 1}, {"joint0": 1, "joint1": True}, {"joint0": 1, "joint1": float("nan")},
    {"joint0": 1, "joint1": 1, "unknown": 1},
])
def test_explicit_slew_requires_a_valid_rate_for_each_joint(rig, slew):
    rig.guard.manifest.document["limits"]["slew"] = slew
    with pytest.raises(AuthorityError, match="limits.slew"):
        arm(rig)
    assert rig.guard.phase == "disabled"


def test_held_output_changes_still_use_actual_send_interval_and_original_deadline(rig):
    guard = arm(rig)
    guard.submit(rig.frame)
    guard.confirm_sent(rig.frame)
    rig.clock.sleep(0.02)
    copy = replace(rig.frame, sequence=2)
    guard.submit(copy, retransmission=True)
    guard.confirm_sent(copy)
    rig.clock.sleep(0.002)
    with pytest.raises(AuthorityError, match="deadline"):
        guard.submit(replace(copy, sequence=3, expires_at=0.1), retransmission=True)
    targets = tuple((name, replace(value, q_des=0.01)) for name, value in copy.targets)
    with pytest.raises(AuthorityError, match="slew limit"):
        guard.submit(replace(copy, sequence=3, targets=targets), retransmission=True)
    assert guard.pending is None


def test_slew_is_measured_since_confirmed_send_and_stale_stop_receipts_rejected(rig):
    guard = arm(rig)
    guard.submit(rig.frame)
    guard.confirm_sent(rig.frame)
    rig.clock.sleep(0.01)
    targets = tuple((name, replace(value, q_des=0.1)) for name, value in rig.frame.targets)
    with pytest.raises(AuthorityError, match="slew limit"):
        guard.submit(replace(rig.frame, sequence=2, targets=targets))
    guard.submit(rig.stop)
    guard.confirm_sent(rig.stop)
    with pytest.raises(AuthorityError, match="outside"):
        guard.confirm_stop(rig.receipt, device_stopped=True)
    assert not guard.stop_confirmed
