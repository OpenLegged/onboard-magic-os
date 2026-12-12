"""Exercise the sender interlocks using only a fictional board and a controllable clock."""

from dataclasses import replace
from queue import Empty, Queue
from types import SimpleNamespace

import pytest

from omo._errors import AuthorityError
from omo.adapter import load_manifest, validate_manifest
from omo.adapter.manifest import read_yaml
from omo.contract import CONTROL, STOP, Receipt
from omo.real import describe, inspect_graph
from omo.real.supervisor import Health, Supervisor, Verification
from tests.omo.conftest import complete_document, control, stop
from tests.omo.test_authority import BOTH, Board, Clock, give_back, take
from tests.omo.test_real_graph import EXAMPLE, Graph


@pytest.fixture
def rig():
    doc = load_manifest(EXAMPLE).document
    base = complete_document()
    for key in ("ownership", "behaviors", "protection", "selfcheck"):
        doc[key] = base[key]
    doc["robot"]["model_asset"] = base["robot"]["model_asset"]
    doc["limits"]["slew"] = {"joint0": 1, "joint1": 1}
    manifest = validate_manifest(doc)
    report = describe(manifest)
    inspect_graph(Graph(), report)
    report.update(read_yaml(EXAMPLE / "recording.json"), action="inspect", calibration_version="1",
                  captured_at=0.0)
    calibration = read_yaml(EXAMPLE / "calibration.yaml")
    board, clock = Board(running=BOTH), Clock()
    seat = take(board, manifest.ownership, clock)
    guard = Supervisor(manifest, "demo", 1, "s1", ttl_s=0.1, health_s=0.5, confirmation_s=0.2,
                       clock=clock)
    health = Health(clock(), 0, False, True, True, True)
    evidence = Verification(**dict.fromkeys(vars(Verification()), True))
    return SimpleNamespace(
        guard=guard, clock=clock, board=board, seat=seat, report=report, calibration=calibration,
        health=health, evidence=evidence, frame=control(target_id="demo", expires_at=0.08),
        stop=stop(target_id="demo"), receipt=Receipt(True, 0, None, 0.0, "demo", 1, "s1", STOP),
    )


def arm(rig):
    rig.guard.arm(rig.report, rig.calibration, rig.seat, rig.health, rig.evidence)
    return rig.guard


def test_all_evidence_defaults_closed(rig):
    with pytest.raises(AuthorityError, match="verification"):
        rig.guard.arm(rig.report, rig.calibration, rig.seat, rig.health)
    assert rig.guard.phase == "disabled"
    assert rig.guard.pending is None
    assert rig.seat.session is None


@pytest.mark.parametrize("key", vars(Verification()))
def test_every_verification_is_required(rig, key):
    rig.evidence = replace(rig.evidence, **{key: False})
    with pytest.raises(AuthorityError, match="verification"):
        arm(rig)


@pytest.mark.parametrize("bad", ["authority", "graph", "source", "profile", "protection", "other"])
def test_unknown_authority_failed_inspection_or_incomplete_profile_do_not_arm(rig, bad):
    if bad == "authority":
        rig.seat = None
    if bad == "graph":
        rig.report["graph_checked"] = False
    if bad == "source":
        rig.report["action"] = "replay"
    if bad == "profile":
        rig.guard.manifest = load_manifest(EXAMPLE)
    if bad == "protection":
        rig.guard.manifest.document["protection"]["stop_receipt"]["verified"] = False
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
        give_back(rig.board, guard.manifest.ownership, rig.seat, rig.clock)
    guard.confirm_stop(rig.receipt, device_stopped=True)
    assert guard.stop_confirmed and not guard.released
    give_back(rig.board, guard.manifest.ownership, rig.seat, rig.clock)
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
    rig.board.fail[("start", "policy_runtime")] = 1
    give_back(rig.board, guard.manifest.ownership, rig.seat, rig.clock)
    guard.confirm_release(ownership_returned=True)
    assert guard.phase == "fault" and guard.stop_confirmed and not guard.released


def test_cached_inspection_cannot_arm_a_new_session(rig):
    rig.clock.sleep(0.6)
    rig.health = replace(rig.health, stamp=rig.clock())
    with pytest.raises(AuthorityError, match="stale or undated"):
        arm(rig)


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
