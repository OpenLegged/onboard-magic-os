"""Board relay timings on an in-memory page, without a robot or ROS."""

import csv
import os
from dataclasses import astuple, replace
from types import SimpleNamespace

import pytest

from omo import local, transport, web_sim
from omo.bus import COMMAND, DETACH, INFO, RECEIPT, STATE, MemoryBus
from omo.contract import ACTIVE, CONTROL, Receipt
from omo.hil.timing import HilTiming
from tests.omo.test_web_sim import BROWSER, FRAME, INITIAL, Page

TELEMETRY = dict(calls=2, compute_ms=21, inference_ms=3.5, receipt_ms=777,
                 metrics={"private": 123456}, readback={"secret": 123456})
ACK = Receipt(True, 1, None, 0, "sim", 1, FRAME.session, CONTROL)
NEXT = replace(INITIAL, sequence=1, stamp=0.02, session=FRAME.session, status=ACTIVE)


def test_the_recording_is_handed_to_the_service_with_the_page_link(tmp_path):
    """A direct run's controls are the controller process's to forward. What its
    endpoint recorded crosses the channel as plain values, and the service saves it."""
    recorded = HilTiming()
    recorded.observe(INITIAL, 0, advanced=True)
    recorded.command(FRAME, INITIAL, .02, TELEMETRY, .01)
    recorded.receipt(True, .012)
    recorded.observe(NEXT, .02, advanced=True)
    recorded.command(replace(FRAME, sequence=2), NEXT, .02, None, .03)
    kept = HilTiming()
    kept.restore(local._unpack(local._pack(recorded.export())))
    assert kept.count == 2 and [astuple(r) for r in kept.rows] == [astuple(r) for r in recorded.rows]
    details, rows = kept.snapshot(.05)
    assert details["pending"] == dict(generation=1, sequence=2, paused=False, elapsed_ms=20,
                                      receipt=False, state=False)
    assert [row.step for row in rows] == [1]
    stats = kept.save(tmp_path / "1.timing.csv")
    assert (stats["steps"], stats["saved"], stats["dropped"], stats["samples"], stats["incomplete"]) == (2, 2, 0, 1, 1)
    assert [row["status"] for row in csv.DictReader((tmp_path / "1.timing.csv").read_text().splitlines())] == [
        "completed", "ended"]


@pytest.mark.parametrize("state_first", [True, False])
def test_same_step_receipt_and_state_waits_overlap(monkeypatch, tmp_path, state_first):
    bus, page = MemoryBus(), Page()
    relay = web_sim.WebSimulation(bus, page)
    timing = HilTiming()
    relay.set_timing(timing)
    now = 0
    monkeypatch.setattr(web_sim, "time", SimpleNamespace(monotonic=lambda: now))
    page.handshake()
    now = .002
    assert relay.timing_snapshot()[0] == {"steps": 0, "waiting_command_ms": 2}
    page.publish(STATE, transport.encode_state(INITIAL))  # unchanged heartbeat
    page.spin(.01)
    now = .025
    bus.publish(COMMAND, transport.encode_frame(FRAME, telemetry=TELEMETRY))
    bus.spin(.01)
    now = .027
    page.publish(STATE, transport.encode_state(replace(INITIAL, paused=True)))
    page.publish(RECEIPT, transport.encode_receipt(replace(ACK, generation=2)))
    page.spin(.01)
    assert timing.rows[-1].receipt_ms is None
    events = [(RECEIPT, transport.encode_receipt(ACK)), (STATE, transport.encode_state(NEXT))]
    if state_first:
        events.reverse()
    now = .030
    page.publish(*events[0])
    page.spin(.01)
    details, rows = relay.timing_snapshot()
    assert not rows and details["steps"] == 1
    assert details["pending"] == dict(sequence=1, generation=1, paused=False, elapsed_ms=5,
                                      receipt=not state_first, state=state_first)
    now = .040
    page.publish(*events[1])
    page.spin(.01)
    assert relay.timing_snapshot()[0] == {"steps": 1, "waiting_command_ms": 10 if state_first else 0}
    relay.set_timing(None)
    path = tmp_path / "1.timing.csv"
    stats = timing.save(path)
    assert stats["compute_overruns"] == 1
    assert stats["actual_hz"] == (33.333 if state_first else 25)
    assert stats["realtime_factor"] == (.6667 if state_first else .5)
    assert stats["inference_ms"]["p99"] == 3.5
    assert stats["state_to_command_ms"]["median"] == 25
    assert stats["receipt_ms"]["max"] == (15 if state_first else 5)
    assert stats["state_wait_ms"]["max"] == (5 if state_first else 15)
    assert stats["period_ms"]["median"] == (30 if state_first else 40)
    text = path.read_text()
    assert "123456" not in text and "777" not in text and FRAME.session not in text
    if os.name == "posix":
        assert path.stat().st_mode & 0o077 == 0
    with pytest.raises(FileExistsError):
        timing.save(path)
    assert path.read_text() == text


def test_bounded_history_keeps_pause_and_unfinished_evidence_out_of_rates(tmp_path):
    timing = HilTiming(capacity=3)
    timing.observe(INITIAL, 0, advanced=True)
    timing.command(FRAME, INITIAL, .02, None, .01)
    timing.receipt(True, .012)
    timing.observe(NEXT, .020, advanced=True)
    timing.command(replace(FRAME, sequence=2), NEXT, .02, TELEMETRY, .030)
    timing.observe(replace(NEXT, paused=True), .040, advanced=False)
    timing.receipt(True, .050)
    timing.observe(replace(NEXT, sequence=2), 10, advanced=True)
    timing.command(replace(FRAME, sequence=3), NEXT, .02, None, 10.01)
    timing.receipt(False, 10.02)
    timing.command(replace(FRAME, generation=2), INITIAL, .02, None, 11)
    path = tmp_path / "2.timing.csv"
    stats = timing.save(path)
    assert (stats["steps"], stats["saved"], stats["dropped"]) == (4, 3, 1)
    assert (stats["samples"], stats["paused"], stats["incomplete"]) == (0, 1, 2)
    assert stats["actual_hz"] is None and stats["compute_overruns"] == 0
    paused, refused, ended = csv.DictReader(path.read_text().splitlines())
    assert paused["step"] == "2" and paused["status"] == "completed" and paused["paused"] == "True"
    assert float(paused["period_ms"]) == 9980
    assert refused["status"] == "refused" and float(refused["receipt_ms"]) == 10
    assert ended["status"] == "ended" and not ended["receipt_ms"] and not ended["compute_ms"]


@pytest.mark.parametrize("event,status", [(DETACH, "detached"), (STATE, "fault")])
def test_detach_or_invalid_physics_closes_only_pending_control(event, status):
    bus, page = MemoryBus(), Page()
    relay = web_sim.WebSimulation(bus, page)
    timing = HilTiming()
    relay.set_timing(timing)
    page.handshake()
    bus.publish(COMMAND, transport.encode_frame(FRAME))
    bus.spin(.01)
    page.publish(event, "{}" if event == DETACH else transport.encode_state(replace(NEXT, stamp=1)))
    page.publish(RECEIPT, transport.encode_receipt(ACK))
    page.spin(.01)
    row, = timing.rows
    assert row.status == status and row.receipt_ms is None and row.period_ms is None


REALTIME = replace(BROWSER, wire="omob/1", protocol_minor=1, clock_modes=("lockstep", "realtime"),
                   default_clock_mode="realtime")
CLOCK = {"plans": [], "fields": [], "clock": {"mode": "realtime", "state_rate_hz": 50, "command_timeout_s": .1}}


def test_realtime_rows_are_the_computed_controls_answered_by_the_next_state_to_arrive(monkeypatch):
    """Realtime counts states and commands apart and sends a control again every 5 ms: a row is a
    computed control, and the first state to arrive after it went out is the one that answers it."""
    bus, page = MemoryBus(), Page()
    relay = web_sim.WebSimulation(bus, page)
    timing = HilTiming()
    relay.set_timing(timing)
    now = 0
    monkeypatch.setattr(web_sim, "time", SimpleNamespace(monotonic=lambda: now))

    def described(generation):
        page.publish(INFO, transport.encode_info(REALTIME))
        page.publish(STATE, transport.encode_state(replace(INITIAL, generation=generation)))
        page.spin(.01)

    def control(sequence, output):
        # As the host in this process hands it over (omo.local.DirectBus): the same output object
        # again is a repeat, a new one a computed control.
        frame = replace(FRAME, generation=2, session="s", sequence=sequence, expires_at=1.0, output=output)
        relay._command(transport.RelayCommand("", frame, None))
        return frame

    def receipt(sequence):
        page.publish(RECEIPT, transport.encode_receipt(Receipt(True, sequence, None, .02, "sim", 2, "s", CONTROL)))
        page.spin(.01)

    def state(**change):
        page.publish(STATE, transport.encode_state(replace(
            INITIAL, generation=2, status=ACTIVE, session="s", **change)))
        page.spin(.01)

    described(1)
    relay._reset(transport.encode_reset(1, project=CLOCK))
    described(2)
    assert relay._clock is not None
    now = .010
    first = control(1, {"ctrl": [1.0]})
    now = .015
    control(2, first.output)  # the same target sent again...
    assert len(timing.rows) == 1
    now = .017
    receipt(2)  # ...whose receipt is not the control's
    assert timing.rows[-1].receipt_ms is None
    now = .018
    receipt(1)
    assert timing.rows[-1].receipt_ms == pytest.approx(8)
    now = .030
    state(sequence=1, stamp=.02)
    [(row)] = timing.rows
    assert (row.state_to_command_ms, row.state_wait_ms, row.period_ms) == pytest.approx((10, 20, 30))
    assert row.status == "completed"
    now = .033
    state(sequence=2, stamp=.04)  # held: the controller has not answered the sample before it
    assert relay.state.sequence == 1
    now = .035
    control(3, {"ctrl": [2.0]})
    assert relay.state.sequence == 2  # delivered once the control went out
    assert (timing.rows[-1].state_to_command_ms, timing.rows[-1].state_wait_ms) == pytest.approx((5, None))
    now = .040
    state(sequence=2, stamp=.04, paused=True)
    assert timing.rows[-1].paused
    now = .045
    receipt(3)
    assert timing.rows[-1].receipt_ms == pytest.approx(10) and timing.rows[-1].status == "pending"
    relay._command(transport.encode_frame(replace(
        FRAME, generation=2, session="s", sequence=3, expires_at=1.0, kind="stop", mode="", output=None)))
    assert [row.status for row in timing.rows] == ["completed", "stopped"]
