"""Web HIL has one board clock and one simulator clock, with bounded in-flight work."""
from dataclasses import replace

import pytest

from omo import transport
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, INFO, RECEIPT, RESET, STATE, MemoryBus
from omo.contract import ACTIVE, CONTROL, PROJECT_MODES, AdapterInfo, Receipt
from omo.host import FAULT, STANDBY, ControlHost
from omo.remote import RemoteAdapter
from omo.sim import SimAdapter
from tests.omo.conftest import ARM_CONTROLLER, write_arm_project

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


class Browser:
    """Publish synthetic clock samples independently of command receipts."""

    def __init__(self, project):
        self.bus = MemoryBus()
        sim = SimAdapter(project.physics.model, project.physics.data)
        info = AdapterInfo("sim", sim.joints, sim.actuation, 2, 0.02, 0.005, PROJECT_MODES, sim.limits)
        self.state = sim.snapshot()
        self.frames = []
        self.delay = 0
        self.reject = False
        self.pending = None
        self.bus.subscribe(RESET, self.reset)
        self.bus.subscribe(COMMAND, self.command)
        self.bus.publish(INFO, transport.encode_info(info), keep=True)
        self.bus.every(0.01, lambda: self.bus.publish(STATE, transport.encode_state(self.state)) if not self.frames else None)

    def reset(self, text):
        generation, _ = transport.decode_web_reset(text)
        self.state = replace(self.state, generation=generation + 1)
        self.bus.publish(STATE, transport.encode_state(self.state))

    def sample(self):
        if self.frames:
            self.state = replace(self.state, sequence=self.state.sequence + 1,
                                 stamp=self.state.stamp + 0.02, session=self.frames[0][1].session, status=ACTIVE)
        self.bus.publish(STATE, transport.encode_state(self.state))

    def command(self, text):
        frame, data = transport.decode_web_command(text)
        if frame.kind == CONTROL:
            assert self.pending is None
            self.frames.append((self.bus.now, frame, data))
            if self.delay:
                self.pending = frame
                return
        self.reply(frame)

    def reply(self, frame):
        refused = self.reject and frame.kind == CONTROL
        receipt = Receipt(not refused, frame.sequence, "denied" if refused else None, self.state.stamp,
                          frame.target_id, frame.generation, frame.session, frame.kind)
        self.bus.publish(RECEIPT, transport.encode_receipt(receipt))

    def answer(self):
        if self.pending is not None:
            self.reply(self.pending)
            self.pending = None


@pytest.fixture
def rig(tmp_path):
    folder = write_arm_project(tmp_path / "arm", controller=ARM_CONTROLLER.replace("target=", "control="))
    model = CompiledProject(folder)
    try:
        page = Browser(model)
        with ControlHost(folder, adapter=RemoteAdapter(page.bus, timeout_s=0.15)) as host:
            yield page, host
    finally:
        model.close()


def test_board_samples_latest_at_50_hz_without_waiting_for_each_state(rig):
    page, host = rig
    # Two samples per control slot. No individual arrival should trigger a computation.
    page.bus.every(0.009, page.sample)
    report = host.run(0.1)
    assert report.state == STANDBY and report.stop_confirmed
    assert report.accepted == 5 and report.rejected == 0
    origin = page.frames[0][0]
    assert [t - origin for t, _, _ in page.frames] == pytest.approx([0, .02, .04, .06, .08])
    assert [f.expires_at for _, f, _ in page.frames] == pytest.approx([.04, .08, .12, .16, .20])
    assert page.frames[0][2]["receipt_ms"] is None


def test_slow_snapshots_do_not_pace_controller_or_extend_sample_expiry(rig):
    page, host = rig
    page.bus.every(0.045, page.sample)
    report = host.run(0.1)
    assert report.accepted == 5 and report.stop_confirmed
    assert [f.expires_at for _, f, _ in page.frames] == pytest.approx([.04, .04, .04, .06, .06])


def test_receipt_can_overlap_computation_without_a_second_command_in_flight(rig, monkeypatch):
    page, host = rig
    page.delay = True
    page.bus.every(0.048, page.answer)
    page.bus.every(0.019, page.sample)
    starts = []
    compute = host.project.compute

    def record(*args, **kwargs):
        starts.append(page.bus.now)
        return compute(*args, **kwargs)

    monkeypatch.setattr(host.project, "compute", record)
    report = host.run(.12)
    assert starts[1] - starts[0] == pytest.approx(.02)
    assert report.accepted == report.steps == 6
    assert report.stop_confirmed and not report.rejected
    assert [frame.sequence for _, frame, _ in page.frames] == list(range(1, report.accepted + 1))
    assert page.frames[1][2]["receipt_ms"] == pytest.approx(48)


@pytest.mark.parametrize("reject", [True, False])
def test_no_new_publish_after_a_refusal_or_missing_ack(rig, reject):
    page, host = rig
    page.bus.every(0.02, page.sample)
    page.delay = not reject
    page.reject = reject
    report = host.run(.5)
    assert report.state == FAULT and report.stop_confirmed
    assert len(page.frames) == report.rejected == 1
    assert ("denied" if reject else "no receipt") in report.reason
    assert page.bus.now < .25


def test_interrupt_preempts_pending_frame_and_confirms_only_stop(rig):
    page, host = rig
    page.delay = True
    page.bus.every(.012, host.adapter.request_interrupt)
    with pytest.raises(KeyboardInterrupt):
        host.run(None)
    assert len(page.frames) == 1 and page.pending.kind == CONTROL
    report = host.interrupt()
    assert report.state == STANDBY and report.stop_confirmed
    assert report.accepted == 0 and report.timings is None
    assert host.adapter.session is None
