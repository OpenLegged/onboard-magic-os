"""A web control consumes exactly one sample and waits for both its receipt and its step."""
from contextlib import closing
from dataclasses import replace

import pytest

from omo import transport
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, INFO, RECEIPT, RESET, STATE, MemoryBus
from omo.contract import ACTIVE, CONTROL, STOP, Receipt
from omo.host import FAULT, STANDBY, ControlHost
from omo.remote import RemoteAdapter
from omo.sim import SimAdapter
from tests.omo.conftest import ARM_CONTROLLER, browser_info, browser_state, write_arm_project

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


class Browser:
    """Two topics can arrive in either order, with arbitrary wall clock delays."""

    def __init__(self, project):
        self.bus = MemoryBus()
        sim = SimAdapter(project.physics.model, project.physics.data)
        info = browser_info(sim.model)
        self.initial = self.state = replace(browser_state(sim.snapshot()), stamp=3.125)
        self.frames = []
        self.stops = []
        self.receipt_delay = self.step_delay = 0
        self.change_receipt = {}
        self.change_state = {}
        self.double_step = False
        self.bus.subscribe(RESET, self.reset)
        self.bus.subscribe(COMMAND, self.command)
        self.bus.publish(INFO, transport.encode_info(info), keep=True)
        self.bus.every(0.01, self.heartbeat)

    def heartbeat(self):
        self.bus.publish(STATE, transport.encode_state(self.state))

    def pause_for(self, seconds, **change):
        """Keep the current sample while a control is held, never advancing physics."""
        until = self.bus.now + seconds

        def beat():
            if self.frames and self.bus.now < until:
                frame = self.frames[-1][1]
                if frame.sequence == self.state.sequence + 1:
                    paused = replace(self.state, status=ACTIVE, session=frame.session, paused=True)
                    self.bus.publish(STATE, transport.encode_state(replace(paused, **change)))

        self.bus.every(.03, beat)

    def reset(self, text):
        generation, _ = transport.decode_web_reset(text)
        self.state = replace(self.initial, generation=generation + 1)
        self.heartbeat()

    def after(self, delay, callback):
        if delay == 0:
            callback()
        elif delay is not None:
            once = [callback]
            self.bus.every(delay, lambda: once.pop()() if once else None)

    def sample(self, frame):
        stamp = self.state.stamp
        for _ in range(4):
            stamp += 0.005
        state = replace(self.state, sequence=self.state.sequence + 1,
                        stamp=stamp, session=frame.session, status=ACTIVE)
        self.state = replace(state, **self.change_state)
        self.heartbeat()
        if self.double_step:
            self.double_step = False
            self.sample(frame)

    def command(self, text):
        frame, data = transport.decode_web_command(text)
        reply = Receipt(True, frame.sequence, None, self.state.stamp,
                        frame.target_id, frame.generation, frame.session, frame.kind)
        if frame.kind == STOP:
            self.stops.append((frame, self.state.sequence))
            self.bus.publish(RECEIPT, transport.encode_receipt(reply))
            return
        self.frames.append((self.bus.now, frame, data))
        reply = replace(reply, **self.change_receipt)
        self.after(self.receipt_delay, lambda: self.bus.publish(RECEIPT, transport.encode_receipt(reply)))
        if reply.accepted:
            self.after(self.step_delay, lambda: self.sample(frame))


@pytest.fixture
def rig(tmp_path, request, monkeypatch):
    # Every step tells the page its numbers, so each step's timings can be read here.
    monkeypatch.setattr("omo.host.DISPLAY_HZ", 50)
    source = ARM_CONTROLLER.replace("target=", "control=")
    if hasattr(request, "param"):
        source = source.replace("control=", f"end_after_steps={request.param}, control=")
    folder = write_arm_project(tmp_path / "arm", controller=source)
    with closing(CompiledProject(folder)) as model:
        page = Browser(model)
        with ControlHost(folder, adapter=RemoteAdapter(page.bus, timeout_s=0.15)) as host:
            yield page, host


@pytest.mark.parametrize("ack,step", [(0, 0), (0.003, 0.048), (0.048, 0.003)])
def test_only_compute_on_a_new_sample_after_the_matching_receipt(rig, monkeypatch, ack, step):
    page, host = rig
    page.receipt_delay, page.step_delay = ack, step
    starts = []
    compute = host.project.compute

    def record(state, **kwargs):
        starts.append((state.sequence, page.bus.now))
        return compute(state, **kwargs)

    monkeypatch.setattr(host.project, "compute", record)
    report = host.run(0.1)
    assert report.state == STANDBY and report.stop_confirmed
    assert report.steps == report.accepted == 5 and report.rejected == 0
    assert report.seconds == pytest.approx(.1)
    assert [seq for seq, _ in starts] == [0, 1, 2, 3, 4]
    assert [f.sequence for _, f, _ in page.frames] == [1, 2, 3, 4, 5]
    assert [f.expires_at for _, f, _ in page.frames] == pytest.approx(
        [page.initial.stamp + i * .02 for i in range(2, 7)]
    )
    # An immediate answer costs only the test bus's single 10 ms spin, no 20 ms pacing.
    elapsed = .01 if ack == step == 0 else .05
    assert [t - starts[0][1] for _, t in starts] == pytest.approx([elapsed * i for i in range(5)])
    assert page.frames[0][2]["receipt_ms"] is None
    for _, _, data in page.frames[1:]:
        assert data["receipt_ms"] == pytest.approx(ack * 1000)
    stop, advanced = page.stops[0]
    assert stop.sequence == advanced == 5


@pytest.mark.parametrize("rig", [3], indirect=True)
def test_unbounded_run_advances_the_project_final_frame_before_stop_and_can_reset(rig):
    page, host = rig
    page.step_delay = 0.034
    for _ in range(2):
        start = len(page.frames)
        report = host.run(None)
        assert report.state == STANDBY and report.stop_confirmed
        assert report.steps == report.accepted and report.timings is None
        assert [f.sequence for _, f, _ in page.frames[start:]] == [1, 2, 3]
        assert report.seconds == pytest.approx(.06)
        assert page.stops[-1][0].sequence == page.stops[-1][1] == 3
        assert page.frames[-3][2]["receipt_ms"] is None
        host.reset()


def test_tick_reports_the_actual_period_and_excludes_physics_from_timings(rig, monkeypatch):
    page, host = rig
    host.start()
    page.receipt_delay, page.step_delay = .003, .055
    clock = iter([1, 1.001, 1.008, 1.060, 1.062, 1.069])
    monkeypatch.setattr(host._timings, "_clock", lambda: next(clock))
    for index in (1, 2):
        result = host.tick()
        assert result.sequence == result.period.sequence == index
        assert result.period.stamp == pytest.approx(result.stamp + .02)
        data = page.frames[-1][2]
        assert data["compute_ms"] == pytest.approx(index)
        assert data["receipt_ms"] == (None if index == 1 else pytest.approx(3))
    host.stop()


@pytest.mark.parametrize("change", [
    {"sequence": 2}, {"generation": 4}, {"session": "elsewhere"}, {"kind": STOP},
    {"target_id": "another"}, {"stamp": 3.145}, {"stamp": 3.1}, None,
    {"accepted": False, "reason": "denied"},
])
def test_no_new_compute_after_wrong_missing_or_refused_receipt(rig, change):
    page, host = rig
    if change is None:
        page.receipt_delay = None
    else:
        page.change_receipt = change
    report = host.run(None)
    assert report.state == FAULT and report.stop_confirmed
    assert len(page.frames) == report.steps == report.rejected == 1
    assert ("denied" if change and "reason" in change else "no receipt") in report.reason
    assert page.bus.now < .25


@pytest.mark.parametrize("change", [
    {"sequence": 0}, {"sequence": 2}, {"stamp": 3.165}, {"stamp": 3.125},
    {"session": "another"}, {"generation": 7}, {"session": None, "status": "idle"}, "double",
])
def test_wrong_or_extra_step_faults_before_another_computation(rig, change):
    page, host = rig
    if change == "double":
        page.double_step = True
    else:
        page.change_state = change
    report = host.run(None)
    assert report.state == FAULT and report.stop_confirmed
    assert len(page.frames) == report.steps == report.accepted == 1


def test_heartbeats_alone_never_complete_even_the_last_control(rig):
    page, host = rig
    page.step_delay = None
    report = host.run(.02)
    assert report.state == FAULT and report.stop_confirmed
    assert report.steps == report.accepted == 1
    assert "silent" in report.reason
    assert page.bus.now < .25


def test_pause_can_hold_multiple_steps_without_recomputing_or_aging_the_next_sample(rig):
    page, host = rig
    page.step_delay = .5  # longer than three timeouts, even for the first control
    page.pause_for(1.1)
    report = host.run(.04)
    assert report.state == STANDBY and report.stop_confirmed
    assert report.seconds == pytest.approx(.04)
    assert [(f.sequence, f.session) for _, f, _ in page.frames] == [(1, host.session), (2, host.session)]
    assert page.frames[1][0] - page.frames[0][0] == pytest.approx(.5, abs=.011)
    assert page.frames[1][2]["receipt_ms"] == pytest.approx(0)
    assert page.stops[0][1] == 2


def test_ordinary_heartbeats_after_pause_still_time_out(rig):
    page, host = rig
    page.step_delay = None
    page.pause_for(.42)
    report = host.run(None)
    assert report.state == FAULT and "silent" in report.reason
    assert report.stop_confirmed and page.stops[0][1] == 0
    assert .5 < page.bus.now < .65


@pytest.mark.parametrize("change", [{"session": "other"}, {"status": "idle"}, {"session": None},
                                    {"generation": 12}, {"sequence": 1, "stamp": 3.145}])
def test_pause_only_holds_the_same_active_sample_of_the_pending_session(rig, change):
    page, host = rig
    page.step_delay = None
    page.pause_for(.6, **change)
    report = host.run(.02)
    assert report.state == FAULT and report.stop_confirmed
    assert page.bus.now < .25 and page.stops[0][1] == 0


def test_pause_does_not_extend_the_receipt_timeout(rig):
    page, host = rig
    page.step_delay = page.receipt_delay = None
    page.pause_for(.6)
    report = host.run(None)
    assert report.state == FAULT and "no receipt" in report.reason
    assert report.stop_confirmed and page.bus.now < .25


def test_stop_interrupts_a_long_pause_without_stepping(rig):
    page, host = rig
    page.step_delay = None
    page.pause_for(2)
    page.after(.6, host.adapter.request_interrupt)
    with pytest.raises(KeyboardInterrupt):
        host.run(None)
    report = host.interrupt()
    assert report.state == STANDBY and report.stop_confirmed
    assert report.seconds == 0 and report.accepted == len(page.frames) == 1
    assert page.stops[0][1] == 0 and host.adapter.session is None
    assert .6 < page.bus.now < .7


@pytest.mark.parametrize("waiting_for_receipt", [False, True])
def test_interrupt_preempts_wait_for_receipt_or_physics_and_confirms_only_stop(rig, waiting_for_receipt):
    page, host = rig
    if waiting_for_receipt:
        page.receipt_delay = None
    page.step_delay = None
    page.bus.every(.012, host.adapter.request_interrupt)
    with pytest.raises(KeyboardInterrupt):
        host.run(None)
    assert len(page.frames) == 1 and page.frames[0][1].kind == CONTROL
    report = host.interrupt()
    assert report.state == STANDBY and report.stop_confirmed
    assert report.accepted == int(not waiting_for_receipt) and report.timings is None
    assert host.adapter.session is None


def test_slow_load_discards_expired_idle_sample_and_waits_for_subscribed_state(tmp_path):
    folder = write_arm_project(tmp_path / "arm")
    with closing(CompiledProject(folder)) as model:
        page = Browser(model)
        adapter = RemoteAdapter(page.bus, timeout_s=.03)
        for _ in range(6):
            page.bus.spin(.01)
        assert adapter.state().status == FAULT
        with ControlHost(folder, adapter=adapter) as host:
            assert host.state == STANDBY
            assert host.run(.02).accepted == 1
            assert page.frames[0][1].generation == page.initial.generation + 1


def test_callback_reset_uses_new_clock_and_only_sends_recomputed_command(tmp_path):
    source = ARM_CONTROLLER.replace("target=constant", "control=constant").replace(
        "    return PolicyController", """
    restarted = False
    def reset_once(action, frame):
        nonlocal restarted
        if frame.index == 1 and not restarted:
            restarted = True
            sim.request_reset("restart")
        return [frame.index, frame.index]
    return PolicyController""").replace(".action()", ".action(modify=reset_once)")
    folder = write_arm_project(tmp_path / "arm", controller=source)
    with closing(CompiledProject(folder)) as model:
        page = Browser(model)
        page.initial = replace(page.initial, stamp=0.)
        with ControlHost(folder, adapter=RemoteAdapter(page.bus)) as host:
            report = host.run(.06)
            assert report.stop_confirmed and report.state == STANDBY
            assert report.seconds == pytest.approx(.06)
            assert [(f.generation, f.sequence, f.output["ctrl"]) for _, f, _ in page.frames] == [
                (2, 1, [0., 0.]), (3, 1, [0., 0.]), (3, 2, [1., 1.]),
            ]
