"""The device sender reads every tick but the project consumes one sample per control step."""

import socket
from dataclasses import replace
from unittest.mock import Mock

import pytest
from botlab.hil import protocol

from omo._errors import AuthorityError
from omo.real import live
from omo.real.commands import CommandEncoder
from omo.real.sender import Sender, latest_sample
from omo.real.step_wire import StepWire
from omo.real.worker import PolicyLink, _Session
from tests.omo.test_real_sender import stamp
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import managed as managed
from tests.omo.test_real_supervisor import rig as rig


def _link(guard, channel):
    names = guard.manifest.document["joints"]["canonical_order"]
    wire = StepWire(names, guard.manifest.input_roles, "position_pd")
    session = _Session(guard.target, guard.generation, guard.session, guard.ttl)
    return PolicyLink(channel, Mock(), session, wire, Mock())


def _reply(policy, frame, start):
    stats = dict(_worker_start=start, compute_ms=1.5, inference_ms=.25, calls=1, cpu_ms=1.)
    return b"C" + policy.wire.pack_reply(frame, stats)


def _request(rig, policy, ms=24):
    guard = rig.guard
    sample = latest_sample(guard.manifest, guard.target, rig.report, stamp(ms))
    policy.request(guard, sample, guard.clock())


def _start(rig, *, target_timeout=.04):
    rig.guard.manifest = rig.guard.manifest.for_live("demo")
    doc = rig.guard.manifest.document
    if target_timeout is not None:
        doc["protection"]["sender_watchdog"]["target_timeout_s"] = target_timeout
    else:
        doc["protection"]["sender_watchdog"].pop("target_timeout_s", None)
    rig.guard.ttl = .04
    guard = arm(rig)
    channel = Mock()
    policy = _link(guard, channel)
    return guard, policy, channel


def test_no_control_clock_until_first_request_and_no_stale_queue(rig):
    guard, policy, channel = _start(rig)
    rig.clock.sleep(.12)  # Setup outlasts three command lifetimes.
    guard.tick(replace(rig.health, stamp=rig.clock()))
    assert guard.phase == "armed" and guard.first_control_at is None
    _request(rig, policy)
    start = policy.requested_at
    first = policy.wire.unpack_request(channel.sendall.call_args.args[0], policy.session)
    assert first[0] == start == .12 and first[1].stamp == pytest.approx(100.02)
    frame = replace(rig.frame, expires_at=guard.clock() + guard.ttl)
    data = _reply(policy, frame, start + .001)
    channel.recv.side_effect = [BlockingIOError(), data[:12], data[12:]]
    policy.process.poll.return_value = None
    for ms in range(2, 20, 2):
        rig.clock.now = start + ms / 1000
        result = policy.poll(guard)
        if ms == 6:
            assert result == frame and policy.telemetry["compute_ms"] == 1.5
        else:
            assert result is None
    channel.sendall.assert_called_once()
    rig.clock.now = start + .02
    _request(rig, policy, 30)
    assert channel.sendall.call_count == 2
    requested, state, stamps, age = policy.wire.unpack_request(channel.sendall.call_args.args[0], policy.session)
    assert requested == rig.clock() and state.stamp == stamps[0] and age == pytest.approx(.010)


def test_silent_worker_does_not_start_delivery_or_target_timer(rig):
    guard, policy, channel = _start(rig)
    channel.recv.side_effect = BlockingIOError()
    policy.process.poll.return_value = None
    rig.clock.sleep(.15)
    _request(rig, policy)
    rig.clock.sleep(.021)
    assert policy.poll(guard) is None
    rig.clock.sleep(.020)
    assert policy.poll(guard) is None
    assert guard.output_deadline is None
    assert guard.sent_sequence is None
    channel.sendall.assert_called_once()


def test_ros_clock_counts_preemption_between_sampling_and_request(rig):
    guard, policy, channel = _start(rig)
    sample = latest_sample(guard.manifest, guard.target, rig.report, stamp(24))
    rig.clock.sleep(.010)
    policy.request(guard, sample, rig.clock(), sampled_at=0.)
    _, _, _, age = policy.wire.unpack_request(channel.sendall.call_args.args[0], policy.session)
    assert age == pytest.approx(.014)
    assert policy.deadline == float("inf")
    rig.clock.sleep(.030)
    channel.recv.return_value = _reply(policy, replace(rig.frame, expires_at=rig.clock() + guard.ttl), .011)
    assert policy.poll(guard).sequence == 1


@pytest.mark.parametrize("event", ["stale", "disconnect", "exit", "expired_delivery"])
def test_optional_target_timer_allows_late_compute_but_still_gates_delivery(rig, event):
    guard, policy, channel = _start(rig, target_timeout=None)
    sender = Sender(guard, send_checked=Mock(return_value=True), stop=lambda _: True)
    policy.log = live.ControlLog()
    _request(rig, policy, 180)
    assert policy.log.current.budget_ms is None
    assert policy.log.current.age_ms == pytest.approx(160)
    rig.clock.now = .090
    frame = replace(rig.frame, expires_at=.130)
    channel.recv.return_value = _reply(policy, frame, .001)
    assert policy.poll(guard) == frame
    sent = sender.tick(recording=rig.report, stamp=stamp(270), frame=frame, requested_at=0.)
    assert sent.sequence == 1 and guard.output_deadline is None
    _request(rig, policy, 270)
    assert policy.due == pytest.approx(.110)
    rig.clock.now = .180
    channel.recv.side_effect = BlockingIOError
    policy.process.poll.return_value = None
    assert policy.poll(guard) is None
    repeat = sender.tick(recording=rig.report, stamp=stamp(360))
    assert repeat.sequence == 2 and repeat.expires_at == pytest.approx(.220)
    assert guard.output_deadline is None
    if event == "exit":
        policy.process.poll.return_value = 1
        with pytest.raises(AuthorityError, match="policy exited"):
            policy.poll(guard)
    elif event == "expired_delivery":
        with pytest.raises(AuthorityError, match="policy expired before send"):
            sender.tick(frame=replace(frame, sequence=2, expires_at=.179), requested_at=.090)
    else:
        guard.tick(replace(rig.health, inputs_fresh=event != "stale", control_connected=event != "disconnect"))
        assert guard.phase == "stopping"
        assert guard.reason == ("stale input" if event == "stale" else "control link lost")


@pytest.mark.parametrize("bad", ["sequence", "deadline", "size"])
def test_control_reply_must_match_request_and_frame_limit(rig, monkeypatch, bad):
    guard, policy, channel = _start(rig, target_timeout=None)
    _request(rig, policy)
    frame = replace(rig.frame, sequence=2 if bad == "sequence" else 1,
                    expires_at=.041 if bad == "deadline" else .040)
    channel.recv.return_value = _reply(policy, frame, 0.)
    if bad == "size":
        monkeypatch.setattr(protocol, "MAX_FRAME_BYTES", len(channel.recv.return_value) - 1)
    with pytest.raises(AuthorityError, match="sequence or deadline|gateway frame size"):
        policy.poll(guard)
    assert policy.sequence == 0 and guard.sent_sequence is None


def test_late_or_missing_display_cannot_mix_decisions_across_steps(rig):
    _, policy, _ = _start(rig)
    local, remote = socket.socketpair()
    with local, remote:
        policy.reports = local
        protocol.send(remote, {"step": 2, "report": {"m": 7}})
        assert policy.report(1) is None
        assert policy.report(2) == {"m": 7}
        remote.close()
        assert policy.report(3) is None


def test_live_replacement_interval_starts_at_first_confirmed_write(rig):
    guard, _, _ = _start(rig)
    rig.clock.sleep(.12)
    frame = replace(rig.frame, expires_at=.15)
    guard.submit(frame, requested_at=.12)
    assert guard.output_deadline is None
    rig.clock.sleep(.002)
    guard.confirm_sent(frame)
    assert guard.first_control_at == pytest.approx(.122)
    assert guard.output_deadline == pytest.approx(.162)
    rig.clock.sleep(.029)
    guard.tick(replace(rig.health, stamp=rig.clock()))
    assert guard.phase == "active"
    rig.clock.sleep(.012)
    guard.tick(replace(rig.health, stamp=rig.clock()))
    assert guard.phase == "stopping"
    assert guard.reason == "command expired since first publish (elapsed 41.000 ms, limit 40.000 ms, overdue 1.000 ms)"


@pytest.mark.parametrize("replace_target", [True, False])
def test_previous_target_can_bridge_q1_steps_28_and_29_without_refresh_on_repeat(rig, replace_target):
    guard, _, _ = _start(rig)
    guard.manifest.document["io"]["rates"]["command_hz"] = 500
    sender = Sender(guard, send_checked=lambda _: True, stop=lambda _: True)
    rig.clock.now = .011514
    sender.tick(recording=rig.report, stamp=stamp(24), frame=replace(rig.frame, expires_at=.039931), requested_at=0.)
    assert guard.output_deadline == pytest.approx(.051514)
    rig.clock.now = .040200
    repeat = sender.tick(recording=rig.report, stamp=stamp(44))
    assert repeat.expires_at == guard.output_deadline == pytest.approx(.051514)
    rig.clock.now = .044
    if replace_target:
        next_frame = replace(rig.frame, sequence=2, expires_at=.061242)
        sender.tick(recording=rig.report, stamp=stamp(46), frame=next_frame, requested_at=.021302)
        assert guard.output_deadline == pytest.approx(.084)
    else:
        with pytest.raises(AuthorityError, match="original command deadline"):
            guard.submit(replace(repeat, sequence=3, expires_at=.061), retransmission=True)
        rig.clock.now = guard.output_deadline
        guard.tick()
        assert guard.phase == "stopping"


@pytest.mark.parametrize("action", ["submit", "confirm_sent"])
def test_expiry_at_handoff_reports_deadline_instead_of_secondary_state_error(rig, action):
    guard, _, _ = _start(rig)
    frame = replace(rig.frame, expires_at=.035)
    guard.submit(frame, requested_at=0.)
    if action == "submit":
        guard.confirm_sent(frame)
        frame = replace(frame, sequence=2, expires_at=.055)
    ms = 40 if action == "submit" else 35
    rig.clock.sleep((ms + 1) / 1000)
    with pytest.raises(AuthorityError, match=rf"command expired .*elapsed {ms+1}.000 ms, limit {ms}.000 ms"):
        getattr(guard, action)(frame)
    assert guard.phase == "stopping"


@pytest.mark.parametrize("write_hz", [50, 500])
def test_one_observation_per_step_with_independent_write_slots(managed, monkeypatch, write_hz):
    guard, clock = managed.guard, managed.clock
    guard.manifest = guard.manifest.for_live("demo")
    guard.manifest.document["io"]["rates"]["command_hz"] = write_hz
    guard.manifest.document["protection"]["sender_watchdog"]["target_timeout_s"] = .04
    guard.ttl = .04
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=clock.sleep)
    requests, writes = [], []
    channel, port = Mock(), Mock()
    policy = _link(guard, channel)

    def request(data):
        requested, state, _, _ = policy.wire.unpack_request(data, policy.session)
        requests.append(requested)
        assert state.stamp == pytest.approx(100.02) and requested == clock()
        frame = replace(managed.frame, sequence=len(requests), expires_at=min(policy.deadline, clock() + guard.ttl))
        channel.recv.return_value = _reply(policy, frame, clock())

    def sample():
        health = replace(managed.health, stamp=clock())
        return health, dict(managed.report, observed=clock()), stamp(24)

    # The controller replies after 1 ms. At equal rates its result must
    # receive this step's only write slot, even if the worker wakes late.
    monkeypatch.setattr(live.select, "select", lambda *_: clock.sleep(.001))
    monkeypatch.setattr(live.time, "sleep", clock.sleep)
    channel.sendall.side_effect = request
    port.sample.side_effect = sample
    port.send.side_effect = lambda frame: writes.append(frame.expires_at) is None
    port.stop.side_effect = lambda frame: guard.finish_commands(frame, port.detach_writer)
    log = live.ControlLog()
    shown = []
    recorder = Mock()
    live._send_loop(guard, port, lambda: clock() < .060, shown.append, policy=policy, log=log, recorder=recorder)
    rows = [call.kwargs for call in recorder.append.call_args_list]
    assert [r["step"] for r in rows] == [1, 2, 3]
    assert [r["write_sequence"] for r in rows] == [1 + i * (write_hz // 50) for i in range(3)]
    assert [r["requested_at"] for r in rows] == requests
    assert [r["published_at"] for r in rows] == pytest.approx([t + .001 for t in requests])
    assert [entry.sequence for entry in shown if entry is not live._RESTORING] == [1, 2, 3]
    assert guard.released and not guard.stop_confirmed
    assert requests == pytest.approx([0., .02, .04])
    assert writes == pytest.approx([at + .04 + (.001 if i else 0)
                                    for at in requests for i in range(write_hz // 50)])
    assert [row.writes for row in log.rows] == [write_hz // 50] * 3
    assert [row.age_ms for row in log.rows] == pytest.approx([4] * 3)
    assert log.current is log.active
    assert log.current.previous_left_ms == pytest.approx(21)
    assert log.current.last_write == len(writes)
    assert log.first.first_output_ms == pytest.approx(1.)


@pytest.mark.parametrize(("delayed", "complete"), [(False, False), (True, False), (True, True)])
def test_native_stream_prepares_once_per_decision_and_accounts_for_every_write(managed, monkeypatch, delayed, complete):
    mapped = Mock(wraps=latest_sample)
    monkeypatch.setattr("omo.real.sender.latest_sample", mapped)
    guard, clock = managed.guard, managed.clock
    guard.manifest = guard.manifest.for_live("demo")
    guard.manifest.document["io"]["rates"]["command_hz"] = 500
    guard.ttl = .04
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=clock.sleep)
    channel, api = Mock(), Mock()
    policy = _link(guard, channel)

    def request(data):
        requested, _, _, _ = policy.wire.unpack_request(data, policy.session)
        if complete and channel.sendall.call_count == 4:
            channel.recv.return_value = b'{"end":"completed"}\n'
            return
        frame = replace(managed.frame, sequence=channel.sendall.call_count, expires_at=requested + guard.ttl)
        channel.recv.return_value = _reply(policy, frame, requested)

    receipts, views = [], []

    def acknowledge(handle, wait, interruptible=False):
        if delayed and not wait:
            return None
        return receipts.pop(0)

    def submit(handle, index, token, fields, expires):
        assert (handle, index) == ("node", 0) and expires > clock()
        before = clock()
        clock.sleep(.0001)
        # The native receipt closes the previous target's row.
        receipts.append((((token - 1) * 10, .0002, .0021, .0001, .0002, .0001), before, clock()))

    def stop(frame):
        assert port._stream is None and port.last_stream_sequence == 30
        guard.finish_commands(frame, port.detach_writer)

    monkeypatch.setattr(live.select, "select", lambda *_: clock.sleep(.001))
    monkeypatch.setattr(live.time, "sleep", clock.sleep)
    channel.sendall.side_effect = request
    api.stream_submit.side_effect = submit
    api.stream_ack.side_effect = acknowledge
    summary = (30, .0003, .0022, .0002, .0001, .0003)
    api.stream_stop.side_effect = lambda handle: (summary, True, None, receipts.pop() if receipts else None, None)
    port = live.RosPort(guard.manifest, guard.target)
    port.output = port._inspected = True
    port._node, port._publisher = Mock(api=api, handle="node"), Mock(index=0)
    port._subscriptions = {"joint_state": 0, "imu": 1}
    port._transport, port._check_writer = Mock(native=True), Mock()
    port._source = managed.report["samples"][-1]["joint_state"]
    port._stamp, port._oldest = stamp(24), 100.02
    port._now_ns = lambda: 100_024_000_000
    port._encode_command = Mock(wraps=CommandEncoder(guard.manifest))
    port._build_command = Mock(side_effect=lambda values: values["sequence"])
    port.sample = Mock(side_effect=lambda: (replace(managed.health, stamp=clock()), managed.report, stamp(24)))
    port.stream_health = Mock(side_effect=lambda: replace(managed.health, stamp=clock()))
    port.stop = stop
    log = live.ControlLog()
    alive = Mock(deadline=1., side_effect=lambda: clock() < (.080 if complete else .060))
    recorder = Mock()
    live._send_loop(guard, port, alive, views.append, policy=policy, log=log, recorder=recorder)

    rows = [call.kwargs for call in recorder.append.call_args_list]
    assert [r["step"] for r in rows] == [1, 2, 3]
    assert [r["write_sequence"] for r in rows] == [1, 11, 21]
    sent = [r for r in log.rows if r.writes]
    assert [r["requested_at"] for r in rows] == [r.requested_at for r in sent]
    assert [r["published_at"] for r in rows] == pytest.approx(
        [r.requested_at + r.first_output_ms / 1000 for r in sent])
    assert [v.sequence for v in views if isinstance(v, live._Display)] == [1, 2, 3]
    assert not receipts
    assert guard.released and not guard.stop_confirmed and port.publish_attempted
    assert log.first.requested_at + log.first.first_output_ms / 1000 == pytest.approx(guard.first_control_at)
    api.stream_start.assert_called_once()
    api.stream_stop.assert_called_once_with("node")
    port._check_writer.assert_called_once()
    assert port._encode_command.call_count == port._build_command.call_count == 3
    assert mapped.call_count == channel.sendall.call_count == 3 + int(complete)
    assert guard.reason == ("completed" if complete else "requested")
    assert port.stream_health.call_count >= 3
    assert sum(call.args[1] for call in api.stream_ack.call_args_list) == (2 + int(complete) if delayed else 0)
    assert [row.gap_late_ms for row in log.rows if row.writes] == pytest.approx([.1, .1, .2])
    assert [row.gap_prepare_ms for row in log.rows if row.writes] == pytest.approx([.2, .2, .1])
    assert [row.gap_publish_ms for row in log.rows if row.writes] == pytest.approx([.1, .1, .3])
    assert all(row.max_prepare_ms + row.slot_wait_ms == pytest.approx(row.wait_send_ms) for row in log.rows if row.writes)
    assert [call.args[2] for call in api.stream_submit.call_args_list] == [1, 2, 3]
    port._transport.publish.assert_not_called()
    assert [row.writes for row in log.rows if row.writes] == [10, 10, 10]
    assert [row.last_write for row in log.rows if row.writes] == [10, 20, 30]
    assert [row.max_send_ms for row in log.rows if row.writes] == pytest.approx([.2, .2, .3])
    assert [row.max_write_gap_ms for row in log.rows if row.writes] == pytest.approx([2.1, 2.1, 2.2])


@pytest.mark.parametrize("first_ms", [23, 68])
def test_late_equal_rate_reply_skips_slots_without_overwriting_a_decision(managed, monkeypatch, first_ms):
    guard, clock = managed.guard, managed.clock
    guard.manifest = guard.manifest.for_live("demo")
    guard.manifest.document["io"]["rates"]["command_hz"] = 50
    guard.manifest.document["protection"]["sender_watchdog"].pop("target_timeout_s", None)
    guard.ttl = .04
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=clock.sleep)
    channel, port = Mock(), Mock()
    policy = _link(guard, channel)
    channel_ready = 0.
    requests, writes = [], []
    first = first_ms / 1000

    def request(_):
        nonlocal channel_ready
        requests.append(clock())
        channel_ready = clock() + (first if len(requests) == 1 else .006)

    def reply(_):
        if clock() < channel_ready:
            raise BlockingIOError
        frame = replace(managed.frame, sequence=len(requests), expires_at=channel_ready + guard.ttl)
        return _reply(policy, frame, requests[-1])

    def wake(_read, _write, _error, timeout):
        clock.sleep(min(timeout, max(0., channel_ready - clock())))

    monkeypatch.setattr(live.select, "select", wake)
    monkeypatch.setattr(live.time, "sleep", clock.sleep)
    channel.sendall.side_effect, channel.recv.side_effect = request, reply
    policy.process.poll.return_value = None
    port.sample.side_effect = lambda: (replace(managed.health, stamp=clock()), managed.report, stamp(24))
    port.send.side_effect = lambda frame: writes.append((clock(), policy.sequence)) is None
    port.stop.side_effect = lambda frame: guard.finish_commands(frame, port.detach_writer)
    log = live.ControlLog()
    live._send_loop(guard, port, lambda: len(writes) < 3, lambda _: None, policy=policy, log=log)
    assert requests == pytest.approx([0., first, first + .020])
    assert [seq for _, seq in writes] == [1, 2, 3]
    assert [t for t, _ in writes] == pytest.approx([first, first + .020, first + .040])
    assert [row.writes for row in log.rows] == [1, 1, 1]
    assert all(row.previous_left_ms is row.output_deadline_ms is None for row in log.rows)


def test_pending_worker_result_is_diagnostic_only_after_expiry(rig):
    guard, policy, channel = _start(rig)
    policy.log = live.ControlLog()
    policy.keyboard = True
    rig.clock.sleep(.125)
    _request(rig, policy)
    assert policy.log.current.late_ms == 0
    stats = dict(_worker_start=rig.clock() + .003, compute_ms=12., inference_ms=2., calls=1, cpu_ms=4.)
    data = b"C" + policy.wire.pack_reply(rig.frame, stats)
    channel.recv.side_effect = [data[:7], data[7:]]
    rig.clock.sleep(.251)
    with pytest.raises(AuthorityError, match="keyboard policy stalled"):
        policy.poll(guard)
    channel.recv.assert_not_called()
    rig.clock.sleep(2.)
    policy.capture_pending(rig.clock)
    row = policy.log.current
    assert row.state == "unconsumed" and row.compute_ms == 12 and row.to_worker_ms == pytest.approx(3)
    assert row.worker_done_ms == pytest.approx(15)
    assert row.reply_ms is row.from_worker_ms is row.first_output_ms is None
    assert row.writes == 0 and policy.telemetry == {}
    assert policy.log.ready is policy.log.active is guard.sent_sequence is None
