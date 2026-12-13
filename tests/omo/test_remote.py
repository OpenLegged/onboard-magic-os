"""Host and adapter in two halves with a bus between them: the chain of
``omo sim``, with every state and every command crossing a transport."""
from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from omo import transport
from omo._errors import AdapterError, HostError
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, INFO, RECEIPT, RESET, STATE, MemoryBus
from omo.contract import (
    ACTIVE,
    CONTROL,
    IDLE,
    STOP,
    STOPPED,
    JointLimits,
    PeriodReport,
    Range,
    Receipt,
)
from omo.host import FAULT, NOT_READY, RUNNING, STANDBY, ControlHost
from omo.remote import RemoteAdapter
from omo.sim import SimAdapter
from omo.sim.node import SimNode
from tests.omo.conftest import FAR, control, native, write_arm_project

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


class Loopback:
    """The simulated robot on one end of a bus. ``record`` starts writing
    its physics down after every period; call it once the host is built, so
    the periods before the host's opening reset are not written."""

    def __init__(self, project, *, node=SimNode, **options):
        self.bus = MemoryBus()
        self.project = CompiledProject(write_arm_project(project, **options))
        self.node = node(self.bus, self.project)
        self.records = []

    @property
    def adapter(self) -> SimAdapter:
        return self.node.adapter

    def record(self) -> None:
        def on_state(_text: str) -> None:
            data = self.adapter.data
            self.records.append(np.concatenate([data.qpos, data.qvel, data.ctrl]))

        self.bus.subscribe(STATE, on_state)

    def close(self) -> None:
        self.project.close()

    def __enter__(self) -> Loopback:
        return self

    def __exit__(self, *_exc) -> None:
        self.close()


class GoneAfterAnswering(SimNode):
    """A sim node that acknowledges one command and is then gone."""

    def __init__(self, bus, project, **options):
        super().__init__(bus, project, **options)
        self.bus = bus

    def _on_command(self, text: str) -> None:
        super()._on_command(text)
        self.bus.cut()


class LosesAJoint(SimNode):
    """A sim node whose states after the first carry one joint fewer than it
    declared."""

    def _publish_state(self) -> None:
        state = self.adapter.snapshot()
        if state.status == ACTIVE:
            state = dataclasses.replace(state, joints=state.joints[:1])
        self._bus.publish(STATE, transport.encode_state(state))


class GarblesAfterCommand(SimNode):
    """A sim node that answers a command and then sends what is not a state."""

    def _on_command(self, text: str) -> None:
        super()._on_command(text)
        self._bus.publish(STATE, "not a state")


class RunsItsPeriodFirst(SimNode):
    """A sim node that runs one period before it takes its first command, as
    an adapter with a device behind it does — the simulated robot itself
    waits for that frame. Over ROS 2 on 2026-12-10 the adapter's own period
    fell between the reset's state and that command's arrival. That period is
    the one the bus timer would have run, so the timer does not run it
    again."""

    def __init__(self, bus, project, **options):
        super().__init__(bus, project, **options)
        self._first = True
        self._ran = False

    def _on_command(self, text: str) -> None:
        if self._first:
            self._first = False
            self._ran = True
            self._run_period()
        super()._on_command(text)

    def _on_period(self) -> None:
        if self._ran:
            self._ran = False
            return
        super()._on_period()


class SaysIdleAfterItTookTheFrame(SimNode):
    """A sim node that takes a command, runs its period, and then reports
    itself idle: that state is newer than the receipt, so it is a verdict."""

    def _publish_state(self) -> None:
        state = self.adapter.snapshot()
        if state.status == ACTIVE:
            state = dataclasses.replace(state, status=IDLE, reason=None)
        self._bus.publish(STATE, transport.encode_state(state))


class SaysItsStateAgain(SimNode):
    """A sim node that sends its state once more as it answers a command,
    before its period runs: what a simulated adapter waiting for its first
    frame sends every period — over a transport it can be the next state the
    host sees after its command."""

    def _on_command(self, text: str) -> None:
        super()._on_command(text)
        self._publish_state()


class DeliversEachCommandTwice(SimNode):
    """A sim node that hands the adapter each control command, and with the
    next one the one before it again: a command frame the transport delivered
    twice, its second copy a period late. The adapter refuses the copy as it
    arrives; the answer to the command itself comes a moment later, as on a
    transport — the two are never in one read."""

    def __init__(self, bus, project, **options):
        super().__init__(bus, project, **options)
        self._last = None
        self._held = None

    def _on_command(self, text: str) -> None:
        if transport.decode_frame(text).kind == CONTROL:
            if self._last is not None:
                super()._on_command(self._last)
            self._last = self._held = text
            return
        super()._on_command(text)

    def _on_period(self) -> None:
        held, self._held = self._held, None
        if held is not None:
            super()._on_command(held)
        super()._on_period()


class AnswersADeliveredTwiceWithNothingMore(SimNode):
    """A sim node that, asked for its second control command, says only that
    the first is old — and nothing of the second."""

    def __init__(self, bus, project, **options):
        super().__init__(bus, project, **options)
        self._control = 0
        self._first = None

    def _on_command(self, text: str) -> None:
        if transport.decode_frame(text).kind == CONTROL:
            self._control += 1
            if self._control == 2:
                super()._on_command(self._first)
                return
            self._first = text
        super()._on_command(text)


def hosted(sim: Loopback, project, **options) -> ControlHost:
    return ControlHost(write_arm_project(project, **options), adapter=RemoteAdapter(sim.bus))


@pytest.mark.parametrize(("order", "mapping"), [((0, 1), None), ((1, 0), [1, 0])])
@pytest.mark.parametrize("floating", [False, True])
def test_over_a_bus_the_chain_reproduces_the_native_torque_sequence(tmp_path, order, mapping, floating):
    options = dict(order=order, mapping=mapping, target=FAR, floating=floating)
    reference = native(write_arm_project(tmp_path / "native", **options))
    with (
        Loopback(tmp_path / "sim", **options) as sim,
        hosted(sim, tmp_path / "host", **options) as host,
    ):
        sim.record()
        summary = host.run(0.8)
    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, 40, 40, 0)
    assert summary.seconds == pytest.approx(0.8)
    # Timed on the host's own clock, a step at a time: each of the 40 had its compute and its answer.
    timings = summary.timings
    assert (timings.steps, timings.compute.count, timings.answer.count) == (40, 40, 40)
    assert timings.period.count == 39 and timings.period_s == pytest.approx(0.02)
    assert len(sim.records) == 40
    assert np.array_equal(np.array(sim.records), reference)


def test_the_adapter_is_known_only_through_what_it_sent(tmp_path):
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        remote = host.adapter
        # 2 is the reset that opened the run, done on the adapter
        assert (remote.target_id, remote.generation, remote.status, remote.time) == ("sim", 2, "idle", 0.0)
        assert remote.joints == sim.adapter.joints
        assert dict(remote.actuation) == dict(sim.adapter.actuation)
        assert (remote.joint_of(0), remote.joint_of(1), remote.joint_of(9)) == ("joint0", "joint1", None)


def test_the_hosts_stop_ends_the_command_on_the_adapter(tmp_path):
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        assert host.adapter.command("stop").reason == "frame: not a CommandFrame"  # refused here, not sent
        host.start()
        host.tick()
        assert (sim.adapter.status, host.adapter.session) == (ACTIVE, host.session)

        receipt = host.stop()

        assert (receipt.accepted, receipt.sequence) == (True, 1)
        assert host.adapter.session is None
        assert (sim.adapter.status, sim.adapter.reason) == (STOPPED, "stop command 1")
        sim.adapter.advance()
        assert sim.adapter.data.ctrl.tolist() == [0.0, 0.0]  # motors off at the next update


def test_a_reset_runs_on_the_adapter(tmp_path):
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        assert host.run(0.1).steps == 5
        assert sim.adapter.time == pytest.approx(0.1)

        host.reset()
        sim.bus.spin(3 * sim.node.period)  # its own period went on; nothing moves until a frame comes

        assert (host.adapter.generation, sim.adapter.generation) == (3, 3)
        assert sim.adapter.time == 0.0  # restored to the start, and held there
        host.start()
        for _ in range(5):
            host.tick()
        assert sim.adapter.time == pytest.approx(0.1)
        host.stop()


def test_nothing_moves_before_the_first_frame_of_a_generation_and_a_late_one_is_taken(tmp_path):
    """Over ROS 2 the first frame had only the time up to the adapter's next
    tick plus one period, and on a slow wire it expired there (a real board,
    2026-12-11)."""
    with Loopback(tmp_path / "sim") as sim:
        states = []
        sim.bus.subscribe(STATE, states.append)
        sim.bus.spin(0.105)  # five of the adapter's own periods, nobody computing

        assert sim.adapter.time == 0.0
        assert len(states) == 5  # still published every period: a host that joins late finds a live adapter

        receipts = []
        sim.bus.subscribe(RECEIPT, lambda text: receipts.append(transport.decode_receipt(text)))
        frame = control(generation=sim.adapter.generation, expires_at=0.04)  # two periods, long gone by the bus clock
        sim.bus.publish(COMMAND, transport.encode_frame(frame))
        sim.bus.spin(0.01)

        assert [(receipt.accepted, receipt.stamp) for receipt in receipts] == [(True, 0.0)]
        assert sim.adapter.status == ACTIVE
        sim.bus.spin(sim.node.period)
        assert sim.adapter.time == pytest.approx(0.02)  # the first period ran under that frame


@pytest.mark.parametrize("periods", [1, 2, 3])
def test_a_run_starts_from_the_reset_state_however_many_periods_passed_before_it(tmp_path, periods):
    """The adapter's own period ran between the reset's state and the host's
    first frame — here one to three times; over ROS 2 that is a timer a reset
    does not re-phase plus a slow wire (a real board, 2026-12-11)."""
    options = dict(target=FAR)
    reference = native(write_arm_project(tmp_path / "native", **options))
    with Loopback(tmp_path / "sim", **options) as sim, hosted(sim, tmp_path / "host", **options) as host:
        sim.record()
        for _ in range(periods):
            sim.bus.spin(sim.node.period)

        host.start()
        first = host.tick()
        assert (first.stamp, first.receipt.stamp) == (0.0, 0.0)  # from the reset state, taken at the adapter's clock 0
        for _ in range(39):
            assert host.tick().period.status == ACTIVE
        host.stop()
        assert (host.state, host.accepted, host.rejected) == (STANDBY, 40, 0)

    assert len(sim.records) == 40 + periods
    assert not np.array(sim.records[:periods]).any()  # its own periods before the first frame: nothing moved
    assert np.array_equal(np.array(sim.records[periods:]), reference)


def test_the_same_state_again_is_not_the_state_after_the_last_one(tmp_path):
    with (
        Loopback(tmp_path / "sim", node=SaysItsStateAgain) as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        sim.bus.spin(0.015)  # the adapter's next period falls after this tick, not inside it
        host.start()
        first = host.tick()

        assert first.receipt.accepted
        assert first.period == PeriodReport(1, 0.02, ACTIVE, None)  # the period ran; the state was not merely repeated
        assert host.state == RUNNING


def test_a_reset_request_for_an_older_generation_is_ignored(tmp_path):
    with Loopback(tmp_path / "sim") as sim:
        current = sim.adapter.generation
        sim.bus.publish(RESET, transport.encode_reset(current - 1))
        sim.bus.spin(0.01)
        assert sim.adapter.generation == current

        sim.bus.publish(RESET, transport.encode_reset(current))
        sim.bus.spin(0.01)
        assert sim.adapter.generation == current + 1


def test_remote_torque_conflict_is_refused_before_the_first_reset(tmp_path):
    with (
        Loopback(tmp_path / "sim", ctrlrange=' ctrlrange="-3 3"') as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        assert host.state == NOT_READY
        assert "wider than the effort range" in host.reason
        assert sim.adapter.generation == 1


def test_a_refusal_on_the_adapter_faults_the_host(tmp_path):
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        host.start()
        sim.adapter.limits["joint0"] = JointLimits(effort=Range(-3, 3))
        report = host.tick()
        refusal = "joint 'joint0': the torque range [-5, 5] is wider than the effort range [-3, 3]"
        assert (host.state, host.reason) == (FAULT, f"command 1 was refused: {refusal}")
        assert (report.receipt.accepted, report.receipt.reason, report.period) == (False, refusal, None)
        assert sim.adapter.data.ctrl.tolist() == [0.0, 0.0]  # a refused command never reaches the motors
        assert (sim.adapter.status, sim.adapter.reason) == (STOPPED, "stop command 1")
        assert sim.adapter.time == 0.0  # a generation whose only control frame was refused is waiting still


def test_a_command_that_cannot_live_a_control_period_is_a_fault(tmp_path):
    with Loopback(tmp_path / "sim") as sim:
        host = ControlHost(
            write_arm_project(tmp_path / "host"), adapter=RemoteAdapter(sim.bus), validity_s=0.01
        )
        with host:
            host.start()
            host.tick()
            assert host.state == FAULT
            assert host.reason == "the adapter stopped: command 1 expired at 0.01 s"


def test_a_first_command_that_arrives_after_the_adapters_next_period_is_not_a_fault(tmp_path):
    with (
        Loopback(tmp_path / "sim", node=RunsItsPeriodFirst) as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        host.start()
        first = host.tick()
        # the period ran before the frame was taken: its state is older than the receipt says
        assert (first.period, first.receipt.stamp) == (PeriodReport(1, 0.02, IDLE, None), 0.02)
        assert host.state == RUNNING

        for _ in range(39):
            assert host.tick().period.status == ACTIVE
        host.stop()

        assert (host.state, host.reason, host.accepted, host.rejected) == (STANDBY, None, 40, 0)
        assert (sim.adapter.status, sim.adapter.reason) == (STOPPED, "stop command 40")


def test_an_adapter_that_reports_idle_after_it_took_the_frame_is_a_fault(tmp_path):
    with (
        Loopback(tmp_path / "sim", node=SaysIdleAfterItTookTheFrame) as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        host.start()
        report = host.tick()
        assert host.state == FAULT
        assert host.reason == "the adapter idle: None"
        assert (report.receipt.accepted, report.receipt.stamp, report.period.stamp) == (True, 0.0, 0.02)
        assert (sim.adapter.status, sim.adapter.reason) == (STOPPED, "stop command 1")


def test_a_state_that_cannot_be_read_stops_the_host_before_any_command(tmp_path):
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        def garble(text: str) -> None:
            if text != "not a state":  # whatever the adapter sends, this follows it
                sim.bus.publish(STATE, "not a state")

        sim.bus.subscribe(STATE, garble)
        sim.bus.spin(0.02)  # one period later, the latest state is not one
        host.start()
        report = host.tick()
        assert host.state == FAULT
        assert host.reason == "input 'state' is not valid; no normal command was sent"
        assert (report.receipt, host.accepted) == (None, 0)
        assert (sim.adapter.status, sim.adapter.reason) == (STOPPED, "stop command 0")  # the stop still named its generation


def test_a_state_after_the_command_that_is_not_readable_is_the_adapters_fault(tmp_path):
    with (
        Loopback(tmp_path / "sim", node=GarblesAfterCommand) as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        host.start()
        report = host.tick()
        assert host.state == FAULT
        assert host.reason == "the adapter fault: a state it sent is not readable"
        assert (report.sequence, report.receipt.accepted, report.period.status) == (1, True, "fault")
        assert (sim.adapter.status, sim.adapter.reason) == (STOPPED, "stop command 1")


def test_a_state_that_lost_a_joint_is_not_mirrored(tmp_path):
    with (
        Loopback(tmp_path / "sim", node=LosesAJoint) as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        host.start()
        assert host.tick().ended is None  # the state after the reset is whole
        report = host.tick()
        assert host.state == FAULT
        assert host.reason == "the state names ['joint0'] and the adapter declares ['joint0', 'joint1']"
        assert (report.sequence, report.receipt, host.accepted) == (None, None, 1)


def test_an_adapter_that_stops_answering_ends_the_run(tmp_path):
    with Loopback(tmp_path / "sim") as sim:
        host = ControlHost(
            write_arm_project(tmp_path / "host"), adapter=RemoteAdapter(sim.bus, timeout_s=0.2)
        )
        with host:
            host.start()
            host.tick()
            sim.bus.cut()
            report = host.tick()
            assert host.state == FAULT
            assert host.reason == "command 2 was refused: no receipt from the adapter within 0.2 s"
            assert (report.receipt.accepted, report.period) == (False, None)


def test_a_command_frame_delivered_twice_is_refused_once_and_costs_the_run_nothing(tmp_path):
    """Its copy a period late is an old sequence to the adapter, and the
    refusal of it is not the answer to the command then in flight: taken for
    one, it ended the run as a refusal of a command that was in fact taken."""
    reference = native(write_arm_project(tmp_path / "native"), steps=5)
    with (
        Loopback(tmp_path / "sim", node=DeliversEachCommandTwice) as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        sim.record()
        answered = []
        sim.bus.subscribe(RECEIPT, lambda text: answered.append(transport.decode_receipt(text)))
        summary = host.run(0.1)

    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, 5, 5, 0)
    copies = [receipt for receipt in answered if not receipt.accepted]
    assert [(receipt.sequence, receipt.reason) for receipt in copies] == [
        (before, f"old sequence {before}: the last applied is {before}; a resend does not extend a command")
        for before in (1, 2, 3, 4)
    ]
    assert [receipt.sequence for receipt in answered if receipt.accepted] == [1, 2, 3, 4, 5, 5]
    assert len(sim.records) == 5 and np.array_equal(np.array(sim.records), reference)


def test_a_receipt_that_answers_another_command_is_no_answer(tmp_path):
    with (
        Loopback(tmp_path / "sim", node=AnswersADeliveredTwiceWithNothingMore) as sim,
        ControlHost(
            write_arm_project(tmp_path / "host"), adapter=RemoteAdapter(sim.bus, timeout_s=0.2)
        ) as host,
    ):
        host.start()
        assert host.tick().receipt.accepted
        report = host.tick()

        assert host.state == FAULT
        assert host.reason == (
            "command 2 was refused: no receipt from the adapter within 0.2 s; the last one answered command 1"
        )
        assert (report.receipt.accepted, report.receipt.sequence, report.period) == (False, 2, None)
        assert (sim.adapter.status, sim.adapter.reason) == (STOPPED, "stop command 2")


def test_no_state_after_an_accepted_command_is_a_silent_adapter(tmp_path):
    with (
        Loopback(tmp_path / "sim", node=GoneAfterAnswering) as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        host.start()
        report = host.tick()
        assert host.state == FAULT
        assert host.reason == "the adapter is silent: no state arrived for this control period"
        assert (report.sequence, report.receipt.accepted, report.period) == (1, True, None)


def test_non_web_adapter_cannot_extend_a_period_with_a_pause_flag(tmp_path):
    class Paused(SimNode):
        def _on_period(self):
            if self._bus.now < 1.5:
                sample = dataclasses.replace(self.adapter.snapshot(), paused=True)
                self._bus.publish(STATE, transport.encode_state(sample))

    with Loopback(tmp_path / "sim", node=Paused) as sim, hosted(sim, tmp_path / "host") as host:
        assert not host.adapter.info.web_hil
        host.start()
        began = sim.bus.now
        report = host.tick()
        assert report.receipt.accepted and report.period is None
        assert host.state == FAULT and "silent" in host.reason
        assert 1.0 <= sim.bus.now - began < 1.1


def test_missing_floating_base_is_refused_before_reset(tmp_path):
    class DropsCoordinates(SimNode):
        def _publish_state(self):
            self._bus.publish(STATE, transport.encode_state(self.adapter.state()))

    with (
        Loopback(tmp_path / "sim", floating=True, node=DropsCoordinates) as sim,
        hosted(sim, tmp_path / "host", floating=True) as host,
    ):
        assert host.state == NOT_READY
        with pytest.raises(HostError, match="floating base"):
            host.start()
        assert sim.adapter.generation == 1
        assert sim.adapter.status == IDLE


def test_an_adapter_that_never_answers_cannot_be_hosted():
    with pytest.raises(AdapterError, match="no description and first state from the adapter within 0.2 s"):
        RemoteAdapter(MemoryBus(), timeout_s=0.2)


def test_an_adapter_whose_description_is_not_understood_cannot_be_hosted():
    bus = MemoryBus()
    bus.publish(INFO, "{}", keep=True)
    with pytest.raises(AdapterError, match="the adapter's description is not understood: target_id"):
        RemoteAdapter(bus)


@pytest.mark.parametrize("changes", [
    {"session": "other"},
    {"generation": 1},
    {"generation": 3},
    {"target_id": "other"},
    {"sequence": 0},
    {"stamp": 0.0, "sequence": 2},
])
def test_a_wrong_or_stale_state_is_not_used_for_another_command(tmp_path, changes):
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        host.start()
        assert host.tick().receipt.accepted
        state = dataclasses.replace(sim.adapter.snapshot(), **changes)
        sim.bus.publish(STATE, transport.encode_state(state))
        sim.bus.spin(0.001)
        assert host.adapter.state().status == FAULT
        report = host.tick()
        assert host.state == FAULT
        assert report.receipt is None
        assert host.accepted == 1
        assert host.stop_confirmed
        assert sim.adapter.status == STOPPED


@pytest.mark.parametrize("changes", [
    None,
    {"kind": CONTROL},
    {"generation": 1},
    {"session": "other"},
    {"target_id": "other"},
    {"sequence": 0},
    {"stamp": 0.0},
])
def test_stop_requires_its_own_matching_receipt_and_blocks_restart(tmp_path, changes):
    class NoStopAnswer(SimNode):
        def _on_command(self, text):
            frame = transport.decode_frame(text)
            if frame.kind != STOP:
                return super()._on_command(text)
            if changes is not None:
                answer = Receipt(
                    True, frame.sequence, None, self.adapter.time,
                    frame.target_id, frame.generation, frame.session, frame.kind,
                )
                self._bus.publish(RECEIPT, transport.encode_receipt(dataclasses.replace(answer, **changes)))

    with (
        Loopback(tmp_path / "sim", node=NoStopAnswer) as sim,
        hosted(sim, tmp_path / "host") as host,
    ):
        summary = host.run(0.02)
        assert summary.state == FAULT
        assert "stop unconfirmed" in summary.reason
        assert summary.stop_confirmed is False and not summary.released
        assert host.adapter.session == host.session
        with pytest.raises(HostError, match="unconfirmed"):
            host.recover()
        with pytest.raises(HostError, match="fault"):
            host.reset()
        with pytest.raises(HostError, match="fault"):
            host.start()


def test_stop_receipt_does_not_claim_remote_session_released(tmp_path):
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        summary = host.run(0.02)
        assert summary.stop_confirmed is True and not summary.released
        assert sim.adapter.session == host.session
        with pytest.raises(HostError, match="reset before starting"):
            host.start()
        host.reset()
        assert sim.adapter.session is None
        assert host.run(0.02).stop_confirmed


def test_duplicate_heartbeat_cannot_extend_the_life_of_a_state(tmp_path):
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        sim.bus.spin(1.1)
        host.start()
        assert host.tick().receipt is None
        assert (host.state, host.accepted, sim.adapter.time) == (FAULT, 0, 0.0)
        assert host.stop_confirmed


@pytest.mark.parametrize(("changes", "problem"), [
    ({"modes": ("effort",)}, "position_pd"),
    ({"control_period": 0.04}, "control period"),
    ({"timestep": 0.001}, "physics timestep"),
])
def test_capability_mismatch_before_first_reset(tmp_path, changes, problem):
    with Loopback(tmp_path / "sim") as sim:
        description = RemoteAdapter(sim.bus).info
        changed = dataclasses.replace(description, **changes)
        sim.bus.publish(INFO, transport.encode_info(changed), keep=True)
        with hosted(sim, tmp_path / "host") as host:
            assert (host.state, sim.adapter.generation) == (NOT_READY, 1)
            assert problem in host.reason


def test_v1_cannot_start_an_active_session(tmp_path):
    with Loopback(tmp_path / "sim") as sim:
        info = dataclasses.replace(RemoteAdapter(sim.bus).info, protocol=1)
        sim.bus.publish(INFO, transport.encode_info(info), keep=True)
        with pytest.raises(AdapterError, match="protocol v2"):
            RemoteAdapter(sim.bus)


def test_interrupt_during_bus_callback_finishes_dispatch_and_confirms_stop(tmp_path, capsys):
    import signal

    from omo._cli import _run_remote

    observed = []

    def interrupted(text):
        frame = transport.decode_frame(text)
        # Simulate SIGINT racing with a control callback and with STOP itself.
        signal.raise_signal(signal.SIGINT)
        observed.append(frame.kind)

    previous = signal.getsignal(signal.SIGINT)
    with Loopback(tmp_path / "sim") as sim, hosted(sim, tmp_path / "host") as host:
        sim.bus.subscribe(COMMAND, interrupted)
        assert _run_remote(host, 1.0) == 130
        assert observed == [CONTROL, STOP]
        assert host.stop_confirmed and sim.adapter.status == STOPPED
    assert signal.getsignal(signal.SIGINT) is previous
    assert '"stop_confirmed": true' in capsys.readouterr().out
