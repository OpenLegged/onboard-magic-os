"""Realtime HIL: scheduling, image ownership, asynchronous receipts and host telemetry."""
from __future__ import annotations

import json
import timeit
from contextlib import closing
from dataclasses import replace

import numpy as np
import pytest

from omo import local, transport
from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, INFO, RECEIPT, STATE, MemoryBus
from omo.contract import (
    ACTIVE,
    CONTROL,
    IDLE,
    STOP,
    CommandFrame,
    InputStatus,
    Receipt,
)
from omo.host import FAULT, ControlHost
from omo.remote import RemoteAdapter
from omo.sim import SimAdapter
from omo.web_sim import WebSimulation
from omo.wire import omob
from tests.omo.conftest import ARM_CONTROLLER, browser_info, browser_state, write_arm_project
from tests.omo.test_web_sim import BROWSER, INITIAL

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")

if omob.load() is None:
    pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}", pytrace=False)

REALTIME_BROWSER = replace(
    BROWSER, wire="omob/1", protocol_minor=1,
    clock_modes=("lockstep", "realtime"), default_clock_mode="realtime",
)


def clock_subscription(state_hz=200, timeout=0.1):
    return {
        "plans": [], "fields": [],
        "clock": {"mode": "realtime", "state_rate_hz": state_hz, "command_timeout_s": timeout},
    }


class DirectPage(MemoryBus):
    connected = True
    connection = 1

    def __init__(self):
        super().__init__()
        self.realtime_flags = []

    def publish(self, topic, text, *, keep=False, expected_connection=None):
        if expected_connection is None or expected_connection == self.connection:
            super().publish(topic, text, keep=keep)

    def is_current(self, connection):
        return self.connected and connection == self.connection

    def set_realtime(self, enabled):
        self.realtime_flags.append(bool(enabled))


def make_realtime(*, state_hz=50, timeout=0.1, local_sim=False, info=REALTIME_BROWSER):
    page = DirectPage()
    bus = None if local_sim else MemoryBus()
    sim = local.LocalSimulation(page, timeout=2) if local_sim else WebSimulation(bus, page)
    page.publish(INFO, transport.encode_info(info), keep=True)
    page.publish(STATE, transport.encode_state(INITIAL))
    page.spin(0.01)
    assert sim.state == INITIAL
    sim._reset(transport.encode_reset(INITIAL.generation, project=clock_subscription(state_hz, timeout)))
    page.publish(INFO, transport.encode_info(info), keep=True)
    page.publish(STATE, transport.encode_state(replace(INITIAL, generation=2)))
    page.spin(0.01)
    assert sim.state.generation == 2 and sim.state.status == IDLE
    assert sim._clock is not None
    return sim, bus, page


def active_state(sequence, stamp, *, generation=2, session="s", **change):
    return replace(INITIAL, generation=generation, sequence=sequence, stamp=stamp,
                   status=ACTIVE, session=session, **change)


def control_frame(sim, sequence, *, session="s", expires_at=None, generation=None, kind=CONTROL):
    state = sim.state() if callable(getattr(sim, "state", None)) else sim.state
    now = sim._trusted_stamp if getattr(sim, "_trusted_stamp", None) is not None else state.stamp
    frame = CommandFrame(
        "sim", state.generation if generation is None else generation,
        session, "omo", "run", sequence,
        now + 1.0 if expires_at is None else expires_at,
        kind, "botlab" if kind == CONTROL else "", (),
        {"ctrl": [0.0]} if kind == CONTROL else None,
    )
    return frame


def send_command(sim, sequence, **change):
    frame = control_frame(sim, sequence, **change)
    sim._command(transport.encode_frame(frame))
    return frame


def feed(page, state):
    page.publish(STATE, transport.encode_state(state))
    page.spin(0.01)


def feed_pending(sim, reader, frames, state):
    arrived = []
    for raw in frames.encode(STATE, state):
        reader.receive(bytearray(raw), arrived)
    [pending] = [payload for topic, payload, _ in arrived if topic == STATE]
    assert isinstance(pending, omob.PendingState)
    sim._observe(pending)
    return pending


def test_paused_heartbeats_do_not_keep_the_service_busy_after_resume():
    sim, _bus, page = make_realtime(state_hz=50)
    send_command(sim, 1)
    feed(page, active_state(1, 0.02))
    assert sim.state.sequence == 1 and sim.state.status == ACTIVE
    assert sim._busy
    paused = active_state(1, 0.02, paused=True)
    send_command(sim, 2)
    for _ in range(3):
        feed(page, paused)
        assert sim.state.paused and sim.state.sequence == 1
        assert not sim._busy
    feed(page, active_state(2, 0.04))
    assert sim.state.sequence == 2 and not sim.state.paused
    assert sim._busy
    send_command(sim, 3)
    feed(page, active_state(3, 0.06))
    assert sim.state.sequence == 3
    assert sim.status()["ready"]


@pytest.mark.parametrize("rate", [50, 200, 250, 500])
def test_states_are_delivered_once_per_control_period_and_intermediates_stay_lazy(monkeypatch, rate):
    sim, _bus, _page = make_realtime(state_hz=rate)
    codec = omob.load()
    encoder, reader = omob.OmobLink(codec), omob.OmobLink(codec)
    reader.set_realtime(True)
    decoded = []
    original = omob.PendingState.decode

    def counted(self):
        decoded.append((self.sequence, self.stamp))
        return original(self)

    monkeypatch.setattr(omob.PendingState, "decode", counted)
    periods, per_period = 6, rate // 50
    delivered = []
    sequence = 0
    for period in range(1, periods + 1):
        send_command(sim, period)
        for _within in range(per_period):
            sequence += 1
            stamp = sequence / rate
            feed_pending(sim, reader, encoder, active_state(sequence, stamp))
        delivered.append((sim.state.sequence, sim.state.stamp))
    assert [item[0] for item in delivered] == [period * per_period for period in range(1, periods + 1)]
    assert sim.skipped_states == 0
    assert len(decoded) == periods
    assert [seq for seq, _ in decoded] == [seq for seq, _ in delivered]


@pytest.mark.parametrize("slow,expected_skipped", [(1.5, 0), (2.5, 1)])
def test_slow_controller_receives_the_latest_state_and_counts_skips(slow, expected_skipped):
    sim, _bus, page = make_realtime(state_hz=200)
    sequence = stamp = 0
    send_command(sim, 1)
    for _ in range(4):
        sequence += 1
        stamp += 1 / 200
        feed(page, active_state(sequence, stamp))
    assert (sim.state.sequence, sim.state.stamp) == (4, pytest.approx(0.02))
    assert sim._busy
    target = 0.02 + slow * 0.02
    while stamp < target - 1e-12:
        sequence += 1
        stamp += 1 / 200
        feed(page, active_state(sequence, stamp))
    send_command(sim, 2)
    assert sim.state.sequence == sequence
    assert sim.state.stamp == pytest.approx(stamp)
    assert sim.skipped_states == expected_skipped


@pytest.mark.parametrize("problem", ["inputs", "nonfinite", "dimensions", "actuator"])
def test_an_invalid_state_is_refused_at_its_delivery(problem):
    sim, _bus, _page = make_realtime(state_hz=200)
    codec = omob.load()
    encoder, reader = omob.OmobLink(codec), omob.OmobLink(codec)
    reader.set_realtime(True)
    send_command(sim, 1)
    for sequence in range(1, 5):
        feed_pending(sim, reader, encoder, active_state(sequence, sequence / 200))
    assert (sim.state.sequence, sim.state.stamp) == (4, pytest.approx(0.02))
    assert sim.skipped_states == 0
    send_command(sim, 2)
    change = {
        "inputs": {"inputs": (InputStatus("simulation", False),)},
        "nonfinite": {"qpos": (float("nan"),)},
        "dimensions": {"qpos": (0.0, 0.0)},
        "actuator": {"sim_data": {"ctrl": (0.0, 0.0)}},
    }[problem]
    # A state between two control periods is only held, never read: the controller works on the
    # latest one, and that one is checked whole before it is handed over.
    for sequence in range(5, 8):
        feed_pending(sim, reader, encoder, active_state(sequence, sequence / 200, **change))
        assert sim.state.sequence == 4
    pending = feed_pending(sim, reader, encoder, active_state(8, 0.04, **change))
    assert sim.state.sequence == 8
    assert sim.state.inputs[-1].name == transport.UNREADABLE
    assert not sim.state.inputs[-1].valid
    assert isinstance(pending, omob.PendingState)
    expected = {
        "inputs": "incomplete simulation sample",
        "nonfinite": "incomplete simulation sample",
        "dimensions": "simulation coordinates exceed scene dimensions",
        "actuator": "simulation actuator buffers do not match the adapter",
    }[problem]
    assert sim._reason == expected


@pytest.mark.parametrize("info", [
    BROWSER,
    replace(REALTIME_BROWSER, clock_modes=("lockstep",), default_clock_mode="lockstep"),
    replace(REALTIME_BROWSER, default_clock_mode="lockstep"),
    replace(REALTIME_BROWSER, protocol_minor=0),
])
def test_only_a_page_offering_realtime_uses_it(info):
    assert not info.offers_realtime


@pytest.mark.parametrize("slow,expected_skipped", [(1.5, 0), (2.5, 1)])
def test_slow_controller_latest_state_in_omob_pipeline(slow, expected_skipped):
    # The same scheduling boundary over the binary page wire, with lazy states.
    sim, _bus, _page = make_realtime(state_hz=200)
    codec = omob.load()
    encoder, reader = omob.OmobLink(codec), omob.OmobLink(codec)
    reader.set_realtime(True)
    sequence = stamp = 0
    send_command(sim, 1)
    for _ in range(4):
        sequence += 1
        stamp += 1 / 200
        feed_pending(sim, reader, encoder, active_state(sequence, stamp))
    assert sim.state.sequence == 4 and sim._busy
    target = 0.02 + slow * 0.02
    while stamp < target - 1e-12:
        sequence += 1
        stamp += 1 / 200
        feed_pending(sim, reader, encoder, active_state(sequence, stamp))
    send_command(sim, 2)
    assert sim.state.sequence == sequence
    assert sim.state.stamp == pytest.approx(stamp)
    assert sim.skipped_states == expected_skipped


def test_each_delivered_state_keeps_its_own_image_bytes():
    sim, _bus, page = make_realtime(state_hz=50)
    codec = omob.load()
    encoder = omob.OmobLink(codec)
    reader = omob.OmobLink(codec)
    reader.set_realtime(True)
    kept = []
    for index in range(1, 200):
        send_command(sim, index)
        pixels = np.full(12, index % 256, dtype=np.uint8)
        state = active_state(index, index * 0.02, sensors={"cam": ({
            "kind": "rgb8", "width": 2, "height": 2, "data": pixels, "channel": 0,
        },)})
        arrived = []
        for raw in encoder.encode(STATE, state):
            reader.receive(bytearray(raw), arrived)
        [pending] = [payload for topic, payload, _ in arrived if topic == STATE]
        assert isinstance(pending, omob.PendingState)
        sim._observe(pending)
        assert sim.state.sequence == index
        sim._receipt(Receipt(True, index, None, sim.state.stamp, "sim", 2, "s", CONTROL))
        image = sim.state.sensors["cam"][0]
        assert type(image) is bytes
        expected = (pixels.astype("<f4") / np.float32(255)).tobytes()
        assert image == expected
        kept.append((image, expected))
        # A later sensor sample changes the cache without touching the state
        # already handed over, nor the file-less bytes it carries.
        later = np.full(12, (index + 1) % 256, dtype=np.uint8)
        for raw in encoder.encode(STATE, active_state(index, index * 0.02, sensors={"cam": ({
                "kind": "rgb8", "width": 2, "height": 2, "data": later, "channel": 0,
        },)})):
            reader.receive(bytearray(raw), arrived)
    for image, expected in kept:
        assert image == expected
    # An intermediate state sampled before a later sensor frame keeps the bytes
    # of its own sample when it is decoded at delivery.
    first = active_state(200, 4.0, sensors={"cam": ({
        "kind": "rgb8", "width": 2, "height": 2,
        "data": np.full(12, 3, dtype=np.uint8), "channel": 0,
    },)})
    later = active_state(201, 4.02, sensors={"cam": ({
        "kind": "rgb8", "width": 2, "height": 2,
        "data": np.full(12, 9, dtype=np.uint8), "channel": 0,
    },)})
    arrived = []
    for raw in encoder.encode(STATE, first):
        reader.receive(bytearray(raw), arrived)
    [pending] = [payload for topic, payload, _ in arrived if topic == STATE]
    for raw in encoder.encode(STATE, later):
        reader.receive(bytearray(raw), arrived)
    assert pending.decode().sensors["cam"][0] == (
        np.full(12, 3, dtype=np.uint8).astype("<f4") / np.float32(255)).tobytes()


def test_server_accepts_sixteen_unanswered_commands_and_rejects_the_next():
    sim, bus, _page = make_realtime(state_hz=50)
    denied = []
    bus.subscribe(RECEIPT, lambda text: denied.append(transport.decode_receipt(text)))
    for sequence in range(1, 17):
        send_command(sim, sequence)
        bus.spin(0.01)
    assert sim._command_count == 16 and len(sim._unanswered) == 16
    send_command(sim, 17)
    bus.spin(0.01)
    assert sim._command_count == 16
    assert len(denied) == 1 and not denied[0].accepted
    assert "too many unanswered commands" in denied[0].reason


def test_server_rejects_expired_and_nonconsecutive_commands():
    sim, bus, page = make_realtime(state_hz=50)
    denied = []
    bus.subscribe(RECEIPT, lambda text: denied.append(transport.decode_receipt(text)))
    send_command(sim, 2)
    bus.spin(0.01)
    assert denied and "next simulation control" in denied[-1].reason
    send_command(sim, 1, expires_at=0.0)
    bus.spin(0.01)
    assert "expired" in denied[-1].reason
    # An accepted command binds the session; its expiry is read on the trusted state clock.
    send_command(sim, 1)
    feed(page, active_state(1, 0.02))
    send_command(sim, 2, session="other")
    bus.spin(0.01)
    assert "session mismatch" in denied[-1].reason


def test_server_stop_waits_for_its_receipt_and_requires_reset():
    sim, bus, page = make_realtime(state_hz=50)
    replies = []
    bus.subscribe(RECEIPT, lambda text: replies.append(transport.decode_receipt(text)))
    send_command(sim, 1)
    feed(page, active_state(1, 0.02))
    stop = control_frame(sim, 1, kind=STOP)
    sim._command(transport.encode_frame(stop))
    assert sim._stop is not None and not sim._confirmed
    send_command(sim, 2)
    bus.spin(0.01)
    assert replies and "unconfirmed" in replies[-1].reason
    receipt = Receipt(True, 1, None, sim.state.stamp, "sim", 2, "s", STOP)
    page.publish(RECEIPT, transport.encode_receipt(receipt))
    page.spin(0.01)
    assert sim._confirmed
    replies.clear()
    send_command(sim, 2)
    bus.spin(0.01)
    assert replies and "reset required after stop" in replies[-1].reason
    sim._reset(transport.encode_reset(sim.state.generation, project=clock_subscription(50)))
    page.publish(INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
    page.publish(STATE, transport.encode_state(replace(INITIAL, generation=3)))
    page.spin(0.01)
    assert sim.status()["ready"]


@pytest.mark.parametrize("problem", [
    "jump", "stamp", "applied_forward", "applied_backwards", "session", "generation",
])
def test_meta_faults_stop_the_round_with_their_reason(problem):
    sim, _bus, page = make_realtime(state_hz=50)
    send_command(sim, 1)
    if problem in ("applied_backwards", "applied_forward"):
        first = active_state(1, 0.02, last_applied_command_seq=1)
    else:
        first = active_state(1, 0.02)
    feed(page, first)
    assert sim.state.sequence == 1
    if problem == "jump":
        bad = active_state(3, 0.04)
    elif problem == "stamp":
        bad = active_state(2, 0.03)
    elif problem == "applied_forward":
        bad = active_state(2, 0.04, last_applied_command_seq=2)
    elif problem == "applied_backwards":
        send_command(sim, 2)
        bad = active_state(2, 0.04, last_applied_command_seq=0)
    elif problem == "session":
        send_command(sim, 2)
        bad = active_state(2, 0.04, session="other")
    else:
        bad = active_state(2, 0.04, generation=3)
    feed(page, bad)
    reason = sim._reason or ""
    expected = {
        "jump": "sequence did not advance by one",
        "stamp": "did not advance one period",
        "applied_forward": "applied a command that was not sent",
        "applied_backwards": "last applied command sequence went backwards",
        "session": "belongs to another session",
        "generation": "unexpected generation change",
    }[problem]
    assert expected in reason
    assert not sim.status()["ready"]
    assert any(not item.valid for item in sim.state.inputs)
    assert sim.skipped_states == 0


def test_realtime_receipts_are_checked_asynchronously_and_refusal_stops():
    bus = MemoryBus()
    sent = []
    bus.subscribe(COMMAND, lambda text: sent.append(transport.decode_web_command(text)))
    bus.publish(INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
    first = [True]

    def initial():
        if first[0]:
            first[0] = False
            bus.publish(STATE, transport.encode_state(INITIAL))
    bus.every(0.005, initial)
    adapter = RemoteAdapter(bus, timeout_s=0.5)
    assert adapter.realtime
    receipt = adapter.command(control_frame(adapter, 1))
    bus.spin(0.001)  # publish delivers to subscribers on spin, not immediately
    assert receipt.accepted and len(sent) == 1 and sent[0][1] is None
    state = active_state(1, 0.02, generation=1)
    sent_state = [False]

    def state_timer():
        if not sent_state[0] and bus.now >= 0.03:
            sent_state[0] = True
            bus.publish(STATE, transport.encode_state(state))

    bus.every(0.005, state_timer)
    period = adapter.advance()
    assert period is not None and period.status == ACTIVE and period.sequence == 1
    # Accept command 1's receipt after the next state, then reject command 2.
    receipt1 = Receipt(True, 1, None, 0.02, "sim", 1, "s", CONTROL)
    bus.publish(RECEIPT, transport.encode_receipt(receipt1))
    bus.spin(0.001)
    assert adapter.receipt_ms is not None
    frame2 = control_frame(adapter, 2)
    assert adapter.command(frame2).accepted
    refusal = Receipt(False, 2, "denied by page", 0.04, "sim", 1, "s", CONTROL)
    bus.publish(RECEIPT, transport.encode_receipt(refusal))
    bus.spin(0.001)
    assert adapter._error == "command 2 was refused: denied by page"
    failed = adapter.advance()
    assert failed is not None and failed.status == FAULT and "denied by page" in failed.reason
    assert not adapter.state().inputs[-1].valid


def test_a_control_goes_out_every_5_ms_until_the_next_state_and_never_from_a_busy_controller():
    bus = MemoryBus()
    sent = []
    bus.subscribe(COMMAND, lambda text: sent.append((bus.now, transport.decode_web_command(text)[0])))
    bus.publish(INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
    script = [(0.0, INITIAL), (0.031, active_state(1, 0.02, generation=1)), (0.120, active_state(2, 0.04, generation=1))]

    def page():
        while script and bus.now >= script[0][0]:
            bus.publish(STATE, transport.encode_state(script.pop(0)[1]))

    bus.every(0.001, page)
    adapter = RemoteAdapter(bus, timeout_s=0.5)
    adapter.repeat(50)
    first = control_frame(adapter, 1)
    assert adapter.command(first).accepted
    assert adapter.advance().status == ACTIVE
    frames = [frame for _, frame in sent]
    assert [frame.sequence for frame in frames] == [1, 2, 3, 4] and adapter.sequence == 4
    assert all(frame.output == first.output and frame.expires_at == first.expires_at for frame in frames)
    gaps = [after - before for (before, _), (after, _) in zip(sent, sent[1:])]
    assert gaps == pytest.approx([0.005] * 3, abs=0.0021)
    # Computing: this thread is not in advance(), so nothing goes out.
    bus.spin(0.02)
    assert len(sent) == 4
    # A late state: three repeats, then silence, and the page's watchdog ends the run.
    assert adapter.command(control_frame(adapter, 5)).accepted
    assert adapter.advance().sequence == 2
    assert [frame.sequence for _, frame in sent] == list(range(1, 9))


def test_stop_is_synchronous_and_the_next_run_needs_a_reset():
    bus = MemoryBus()
    sent = []
    bus.subscribe(COMMAND, lambda text: sent.append(transport.decode_web_command(text)))
    bus.publish(INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
    first = [True]

    def initial():
        if first[0]:
            first[0] = False
            bus.publish(STATE, transport.encode_state(INITIAL))
    bus.every(0.005, initial)
    adapter = RemoteAdapter(bus, timeout_s=0.5)
    adapter.command(control_frame(adapter, 1))
    stop = control_frame(adapter, 1, kind=STOP)
    answered = [False]

    def answer():
        if not answered[0] and sent and sent[-1][0].kind == STOP:
            answered[0] = True
            bus.publish(RECEIPT, transport.encode_receipt(
                Receipt(True, 1, None, 0.0, "sim", 1, "s", STOP)))
    bus.every(0.05, answer)
    before = bus.now
    receipt = adapter.command(stop)
    assert receipt.accepted and bus.now >= before + 0.05
    assert sent[-1][0].kind == STOP


def test_reset_with_info_and_without_info_drops_old_queued_states():
    for with_info in (True, False):
        sim, _bus, page = make_realtime(state_hz=50)
        send_command(sim, 1)
        feed(page, active_state(1, 0.02))
        assert sim.state.sequence == 1 and sim._busy
        feed(page, active_state(2, 0.04))
        assert sim._latest is not None and sim.state.sequence == 1
        sim._reset(transport.encode_reset(2, project=clock_subscription(50)))
        assert sim._latest is None
        # A state queued before the reset is discarded even if it arrives mid-reset.
        feed(page, active_state(2, 0.04))
        assert sim.state.generation == 2 and sim.state.sequence == 1
        if with_info:
            page.publish(INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
            page.spin(0.01)
        page.publish(STATE, transport.encode_state(replace(INITIAL, generation=3)))
        page.spin(0.01)
        assert sim.state.generation == 3 and sim.state.status == IDLE
        assert sim._clock is not None
        send_command(sim, 1)
        feed(page, active_state(1, 0.02, generation=3))
        assert sim.state.generation == 3 and sim.state.sequence == 1
        assert sim.status()["ready"]


def test_reconnect_and_old_pages_do_not_inherit_realtime_or_change_reset_bytes(tmp_path):
    # Reconnect to a new page offering realtime: still lockstep until its reset clock arrives.
    sim, _bus, page = make_realtime(state_hz=50)
    assert sim._clock is not None
    page.connection = 2
    page.publish(INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
    page.publish(STATE, transport.encode_state(INITIAL))
    page.spin(0.01)
    assert sim._clock is None and page.realtime_flags[-1] is False
    assert sim._latest is None and sim._meta is None and not sim._busy
    assert sim.state.status == IDLE and sim.state.sequence == 0
    assert sim.state.session is None and sim.state.generation == 3
    assert sim.status()["ready"]

    # An old page without clock_modes, or with lockstep default, stays on lockstep
    # and receives exactly the reset bytes it did before realtime existed.
    class OldAdapter:
        remote = True
        target_id = "sim"

        def __init__(self, info, sample, captured):
            self.info = info
            self.generation = 0
            self._state = replace(sample, stamp=0.0)
            self._captured = captured

        @property
        def time(self):
            return self._state.stamp

        def state(self):
            return self._state

        def reset(self, *, project=None):
            self._captured.append(transport.encode_reset(self.generation, project=project))
            self.generation += 1
            self._state = replace(self._state, generation=self.generation)
            return self.generation

    for label, change in (
        ("missing-modes", {}),
        ("lockstep-default", {"clock_modes": ("lockstep",), "default_clock_mode": "lockstep"}),
    ):
        folder = write_arm_project(tmp_path / f"old-{label}")
        captured = []
        with closing(CompiledProject(folder)) as project:
            sim = SimAdapter(project.physics.model, project.physics.data)
            sample = browser_state(sim.snapshot())
            info = replace(browser_info(sim.model), **change)
            project.prepare(info)
            baseline = transport.encode_reset(0, project=project.web_subscription())
            adapter = OldAdapter(info, sample, captured)
            with ControlHost(folder, adapter=adapter):
                pass
            assert captured == [baseline]
            document = json.loads(captured[0])
            assert "clock" not in document["project"]
            # Lockstep subscriptions carry neither the realtime clock nor rate_hz.
            assert "rate_hz" not in json.dumps(document["project"])


def test_state_hz_defaults_to_physics_rate_and_rejects_invalid_values(tmp_path):
    folder = write_arm_project(tmp_path / "arm", controller=ARM_CONTROLLER)
    with closing(CompiledProject(folder)) as project:
        project.prepare()
        assert project.state_rate_hz == project.physics_hz == 200
        clock = project.web_subscription(realtime=True)["clock"]
        assert clock == {"mode": "realtime", "state_rate_hz": 200, "command_timeout_s": 0.1}
    runtime = folder / "config" / "runtime.yaml"
    runtime.parent.mkdir(exist_ok=True)
    runtime.write_text("state_hz: 100\n", encoding="utf-8")
    with closing(CompiledProject(folder)) as project:
        project.prepare()
        assert project.state_rate_hz == 100
        subscription = project.web_subscription(realtime=True)
        assert subscription["clock"]["state_rate_hz"] == 100
        assert subscription == project.web_subscription(realtime=True)
    runtime.write_text("state_hz: 150\n", encoding="utf-8")
    with closing(CompiledProject(folder)) as project:
        with pytest.raises(AdapterError) as error:
            _ = project.state_rate_hz
        assert "expected one of 50, 100, 200" in str(error.value)


def test_measure_single_intermediate_state_processing_time():
    sim, _bus, _page = make_realtime(state_hz=50)
    codec = omob.load()
    encoder = omob.OmobLink(codec)
    reader = omob.OmobLink(codec)
    reader.set_realtime(True)
    frames = [bytes(raw) for raw in encoder.encode(STATE, active_state(1, 0.02))]

    def process():
        arrived = []
        for raw in frames:
            reader.receive(bytearray(raw), arrived)
        sim._observe(arrived[-1][1])

    process()  # warm up and leave the service busy with an intermediate sample
    timer = timeit.Timer(process)
    number = 300
    best = min(timer.repeat(repeat=3, number=number)) / number * 1e6
    print(f"service intermediate state processing: {best:.2f} us/frame", flush=True)


def test_realtime_acknowledges_controls_from_state_last_applied_command_seq():
    bus = MemoryBus()
    bus.publish(INFO, transport.encode_info(REALTIME_BROWSER), keep=True)
    first = [True]

    def initial():
        if first[0]:
            first[0] = False
            bus.publish(STATE, transport.encode_state(INITIAL))

    bus.every(0.005, initial)
    adapter = RemoteAdapter(bus, timeout_s=0.5)
    assert adapter.realtime
    receipt = adapter.command(control_frame(adapter, 1))
    assert receipt.accepted
    assert len(adapter._unanswered) == 1
    assert adapter.receipt_ms is None
    # Advance bus clock and deliver STATE carrying last_applied_command_seq = 1 without any RECEIPT frame.
    bus.spin(0.003)
    bus.publish(STATE, transport.encode_state(active_state(1, 0.02, generation=1, last_applied_command_seq=1)))
    bus.spin(0.001)
    assert len(adapter._unanswered) == 0
    assert adapter.receipt_ms is not None and adapter.receipt_ms > 0
