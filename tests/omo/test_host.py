"""The control host: BotLab project -> graph -> typed command -> adapter. The
chain reproduces the native runner's torque sequence, and every failure ends
in a stop frame."""
import dataclasses
from types import SimpleNamespace

import numpy as np
import pytest

import omo.host as host_module
from omo._errors import HostError
from omo.contract import CONTROL, POSITION_PD, STOP, InputStatus, JointLimits, PositionPd, Range
from omo.host import DISCONNECTED, FAULT, NOT_READY, RUNNING, STANDBY, ControlHost
from omo.sim import ACTIVE, STOPPED, SimAdapter
from tests.omo.conftest import (
    ARM_CONTROLLER,
    CUSTOM_CONTROLLER,
    FAR,
    NO_PLAN_MAIN,
    native,
    write_arm_project,
)

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


def f32(value):
    """The plan's numbers are float32 before the frame carries them."""
    return float(np.float32(value))


class Recording(SimAdapter):
    """The sim adapter, keeping every frame it was handed."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.frames = []

    def command(self, frame):
        self.frames.append(frame)
        return super().command(frame)


class Blind(Recording):
    """The same adapter reporting an IMU that is not valid."""

    def state(self):
        return dataclasses.replace(
            super().state(),
            inputs=(InputStatus("joint_state", True), InputStatus("imu", False)),
        )


@pytest.fixture()
def recording(monkeypatch):
    monkeypatch.setattr(host_module, "SimAdapter", Recording)


def through_omo(project, steps=40):
    records = []
    with ControlHost(project) as host:
        host.start()
        for _ in range(steps):
            host.tick()
            data = host.adapter.data
            records.append(np.concatenate([data.qpos, data.qvel, data.ctrl]))
    return np.array(records)


@pytest.mark.parametrize("floating", [False, True])
@pytest.mark.parametrize(("order", "mapping"), [((0, 1), None), ((1, 0), [1, 0])])
def test_the_chain_reproduces_the_native_torque_sequence(tmp_path, floating, order, mapping):
    options = dict(floating=floating, order=order, mapping=mapping, target=FAR)
    reference = native(write_arm_project(tmp_path / "native", **options))
    actual = through_omo(write_arm_project(tmp_path / "omo", **options))
    assert np.array_equal(actual, reference)
    assert np.max(np.abs(reference[:, -2:])) == 7.0


def test_feedforward_reaches_each_physics_substep_before_clipping_in_actuator_order(tmp_path):
    source = ARM_CONTROLLER.replace("target=", "kp=0., kd=0., tau_ff=constant([8., -.25]), target=")
    options = dict(order=(1, 0), mapping=[1, 0], controller=source)
    reference = native(write_arm_project(tmp_path / "native", **options))
    actual = through_omo(write_arm_project(tmp_path / "omo", **options))
    assert np.array_equal(actual, reference)
    np.testing.assert_array_equal(actual[:, -2:], np.tile([-.25, 5.], (len(actual), 1)))


def test_the_lifecycle_runs_from_standby_and_back(tmp_path):
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        assert (host.state, host.reason) == (STANDBY, None)
        assert host.adapter.generation == 2  # the reset that opened the run

        session = host.start()
        assert (host.state, host.session) == (RUNNING, session)
        report = host.tick()
        assert (report.step, report.sequence, report.ended) == (1, 1, None)
        assert (report.receipt.accepted, report.period.status) == (True, ACTIVE)
        assert host.adapter.session == session
        assert host.tick().sequence == 2
        assert (host.steps, host.accepted, host.rejected) == (2, 2, 0)

        assert host.stop().accepted
        assert (host.state, host.adapter.status, host.adapter.session) == (
            STANDBY, STOPPED, None,
        )
        with pytest.raises(HostError, match="cannot tick while the host is standby"):
            host.tick()

        host.reset()
        assert (host.adapter.generation, host.sequence) == (3, 0)
        assert host.project.physics.data.time == 0.0
        assert host.start() != session


def noting_gc(seen, state):
    """Stand in for ``gc`` inside the host: each call is noted with the host's state."""
    def note(call):
        return lambda: seen.append((call, state()))
    return SimpleNamespace(collect=note("collect"), freeze=note("freeze"), unfreeze=note("unfreeze"))


def test_start_collects_then_freezes_before_running_no_tick_touches_gc_and_stop_and_close_thaw(monkeypatch, tmp_path):
    # On the board a full collection inside the loop stalled a 200 Hz run and let commands
    # expire, so it belongs before the loop, while still in standby. What survives is then
    # frozen (Instagram's pattern) so the automatic collections inside the loop never rescan
    # the modules and models the session began with — and a frozen interpreter never outlives
    # its session: stop and close thaw it; a tick and a reset between sessions touch nothing.
    seen = []
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        monkeypatch.setattr(host_module, "gc", noting_gc(seen, lambda: host.state))
        host.start()
        for _ in range(3):
            host.tick()
        host.stop()
        host.reset()
        host.start()
    assert seen == [
        ("collect", STANDBY), ("freeze", STANDBY),  # start: collected, then frozen, before RUNNING
        ("unfreeze", STANDBY),  # stop
        ("collect", STANDBY), ("freeze", STANDBY),  # start again: the ticks and reset in between called nothing
        ("unfreeze", STANDBY),  # close, stopping the running host
    ]


def test_a_fault_thaws_the_gc_and_closing_the_faulted_host_has_nothing_left_to_thaw(monkeypatch, tmp_path):
    monkeypatch.setattr(host_module, "SimAdapter", Blind)
    seen = []
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        monkeypatch.setattr(host_module, "gc", noting_gc(seen, lambda: host.state))
        host.start()
        host.tick()  # its invalid IMU faults the run at the first step
        assert (host.state, host._gc_frozen) == (FAULT, False)
        assert [call for call, _ in seen] == ["collect", "freeze", "unfreeze"]
    assert [call for call, _ in seen] == ["collect", "freeze", "unfreeze"]


def test_each_step_turns_the_plan_output_into_one_named_command(recording, tmp_path):
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        host.start()
        host.tick()
        [frame] = host.adapter.frames
        assert (frame.target_id, frame.generation, frame.session) == ("sim", 2, host.session)
        assert (frame.controller, frame.task, frame.sequence) == ("omo", "run", 1)
        assert (frame.kind, frame.mode) == (CONTROL, POSITION_PD)
        assert frame.expires_at == pytest.approx(2 / 50)  # two control periods
        assert dict(frame.targets) == {
            "joint0": PositionPd(f32(0.2), 0.0, 10.0, 0.5, 0.0, -5.0, 5.0),
            "joint1": PositionPd(f32(-0.3), 0.0, 20.0, f32(0.8), 0.0, -7.0, 7.0),
        }
        assert host.tick().sequence == 2
        assert host.adapter.frames[1].expires_at == pytest.approx(0.02 + 2 / 50)


def test_a_joint_is_found_through_its_actuator_not_through_the_plan_slot(recording, tmp_path):
    # The plan's first slot drives the second actuator. joint0 is still the
    # joint named joint0, whatever slot the plan keeps it in.
    project = write_arm_project(tmp_path / "arm", order=(1, 0), mapping=[1, 0])
    with ControlHost(project) as host:
        host.start()
        host.tick()
        [frame] = host.adapter.frames
        assert host.adapter.actuation["joint0"].actuator == 1
        assert {name: target.q_des for name, target in frame.targets} == {
            "joint0": f32(0.2), "joint1": f32(-0.3),
        }


def test_a_static_pd_limit_conflict_refuses_start_before_reset_or_output(recording, tmp_path):
    project = write_arm_project(tmp_path / "arm", ctrlrange=' ctrlrange="-3 3"')
    with ControlHost(project) as host:
        assert host.state == NOT_READY
        with pytest.raises(HostError, match="torque range"):
            host.start()
        assert host.adapter.generation == 1
        assert not host.adapter.frames


def test_a_refused_command_faults_the_host_and_stops(recording, tmp_path):
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        host.start()
        # A stricter actuator limit took effect after the static check.
        host.adapter.limits["joint0"] = JointLimits(effort=Range(-3, 3))
        report = host.tick()
        refusal = "joint 'joint0': the torque range [-5, 5] is wider than the effort range [-3, 3]"
        assert (host.state, host.rejected, host.accepted) == (FAULT, 1, 0)
        assert (report.ended, host.reason) == (f"command 1 was refused: {refusal}",) * 2
        assert (report.sequence, report.receipt.accepted, report.receipt.reason) == (
            1, False, refusal,
        )
        assert [frame.kind for frame in host.adapter.frames] == [CONTROL, STOP]
        assert host.adapter.time == 0.0  # physics never moved on a refused command

        with pytest.raises(HostError, match="cannot start while the host is fault"):
            host.start()
        host.recover()
        assert (host.state, host.reason) == (STANDBY, None)


def test_an_invalid_input_sends_no_normal_command(monkeypatch, tmp_path):
    monkeypatch.setattr(host_module, "SimAdapter", Blind)
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        host.start()
        report = host.tick()
        reason = "input 'imu' is not valid; no normal command was sent"
        assert (host.state, host.reason, report.ended) == (FAULT, reason, reason)
        assert [frame.kind for frame in host.adapter.frames] == [STOP]
        assert host.adapter.time == 0.0
        assert (host.accepted, host.rejected) == (0, 0)


def test_a_controller_exception_stops_the_robot_and_is_raised(monkeypatch, recording, tmp_path):
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        host.start()
        host.tick()

        def explode(*_args, **_kwargs):
            raise ValueError("policy exploded")

        monkeypatch.setattr(host.project, "compute", explode)
        with pytest.raises(ValueError, match="policy exploded"):
            host.tick()
        assert host.state == FAULT
        assert host.reason == "the controller raised ValueError: policy exploded"
        assert [frame.kind for frame in host.adapter.frames] == [CONTROL, STOP]
        assert (host.adapter.status, host.adapter.session) == (STOPPED, None)
        host.adapter.advance()
        assert host.adapter.data.ctrl.tolist() == [0.0, 0.0]  # motors off at the next update


def test_a_command_that_cannot_live_a_control_period_is_a_fault(tmp_path):
    with ControlHost(write_arm_project(tmp_path / "arm"), validity_s=0.01) as host:
        host.start()
        host.tick()
        assert host.state == FAULT
        assert host.reason == "the adapter stopped: command 1 expired at 0.01 s"


@pytest.mark.parametrize(("main", "controller"), [
    (NO_PLAN_MAIN, None),
    (None, CUSTOM_CONTROLLER),
])
def test_joint_backend_requires_static_outputs(tmp_path, main, controller):
    options = {"main": main} if main else {"controller": controller}
    with ControlHost(write_arm_project(tmp_path / "arm", **options)) as host:
        assert host.state == NOT_READY
        assert host.reason == ("a joint backend requires a static controller output" if controller
                               else "the project did not register a controller")
        assert host.adapter.generation == 1
        with pytest.raises(HostError, match="cannot start while the host is not_ready"):
            host.start()


def test_run_reports_what_happened(tmp_path):
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        summary = host.run(0.2)
        assert (summary.seconds, summary.steps) == (pytest.approx(0.2), 10)
        assert (summary.accepted, summary.rejected) == (10, 0)
        assert (summary.state, summary.reason) == (STANDBY, None)
        assert list(summary.joints) == ["joint0", "joint1"]
        assert host.state == STANDBY
        with pytest.raises(HostError, match="seconds must be a positive number"):
            host.run(0)


def test_an_interrupt_ends_the_run_as_a_stop_does_and_says_so(tmp_path, recording):
    with ControlHost(write_arm_project(tmp_path / "arm")) as host:
        host.start()
        for _ in range(5):
            host.tick()
        summary = host.interrupt()
        # Its stop frame went out — the sixth frame, after five commands — and the robot was
        # released: as after a run.
        assert [frame.kind for frame in host.adapter.frames] == [CONTROL] * 5 + [STOP]
        assert (host.adapter.status, host.adapter.session) == (STOPPED, None)
        assert host.state == STANDBY
        assert (summary.seconds, summary.steps) == (pytest.approx(0.1), 5)
        assert (summary.accepted, summary.rejected) == (5, 0)
        assert (summary.state, summary.reason) == (STANDBY, "stopped by an interrupt")
        assert list(summary.joints) == ["joint0", "joint1"]
        # Nothing going, there is no run to end.
        with pytest.raises(HostError, match="cannot interrupt while the host is standby"):
            host.interrupt()


def test_closing_a_running_host_stops_first(tmp_path):
    host = ControlHost(write_arm_project(tmp_path / "arm"))
    host.start()
    host.tick()
    host.close()
    assert host.state == DISCONNECTED
    assert (host.adapter.status, host.adapter.session) == (STOPPED, None)


def test_the_page_is_told_display_numbers_at_ten_hertz_and_news_at_once():
    timings = {"compute_ms": 3.0, "receipt_ms": None}
    host = SimpleNamespace(
        _advanced=0, _told=None, adapter=SimpleNamespace(receipt_ms=1.0),
        _project=SimpleNamespace(control_hz=50, telemetry=lambda: {"calls": 1}),
        _timings=SimpleNamespace(latest_ms=lambda: dict(timings)),
    )

    def tell(step, code=0, keys=("KeyW",), events=(), compute=3.0):
        host._advanced, timings["compute_ms"] = step, compute
        result = SimpleNamespace(
            decisions=[{"nodeId": "gait", "stateCode": code, "elapsedSteps": step, "simTime": step / 50}],
            claimed_keys=list(keys), scene_events=list(events))
        return ControlHost._telemetry(host, result)

    assert [tell(step) is not None for step in range(11)] == [step % 5 == 0 for step in range(11)]
    assert tell(11, events=[{"push": 1}]) == {"calls": 1, "compute_ms": 3.0, "receipt_ms": 1.0}
    assert tell(12) is None
    assert tell(13, code=1) is not None and tell(14, code=1) is None  # a switch, once
    assert tell(16, code=1, keys=("KeyA", "KeyW")) is not None
    assert tell(17, code=1, keys=("KeyA", "KeyW")) is None
    assert tell(18, code=1, keys=("KeyA", "KeyW"), compute=20.5)["compute_ms"] == 20.5  # late
