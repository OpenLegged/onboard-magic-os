"""Simulation protocol boundary tests. No ROS installation, robot or web UI required."""

import json
from dataclasses import replace

import pytest
from botlab._compat import zip

from omo import transport
from omo._errors import OmoError
from omo.bus import COMMAND, INFO, RECEIPT, RESET, STATE, MemoryBus
from omo.contract import (
    Actuation,
    AdapterInfo,
    CommandFrame,
    InputStatus,
    JointSample,
    Receipt,
    RobotState,
)
from omo.hil.timing import HilTiming
from omo.manage import Refused
from omo.ros.serve import _inspection, run
from omo.web_sim import WebSimulation
from omo.wire import bus as wire

BROWSER = AdapterInfo.browser(nq=1, nv=1, nu=1, control_period=.02, timestep=.005)
INITIAL = RobotState("sim", 1, 0, 0, "idle", (), (InputStatus("simulation", True),),
                     qpos=(0.0,), qvel=(0.0,))
FRAME = CommandFrame("sim", 1, "session", "c", "task", 1, 0.04, mode="botlab", output={"ctrl": [0.0]})


class Page(MemoryBus):
    connected = True
    connection = 1

    def publish(self, topic, text, *, keep=False, expected_connection=None):
        if expected_connection is None or expected_connection == self.connection:
            super().publish(topic, text, keep=keep)

    def handshake(self):
        self.publish(INFO, transport.encode_info(BROWSER))
        self.publish(STATE, transport.encode_state(INITIAL))
        self.spin(0.01)


def test_idle_marker_excludes_prior_commands_and_reconnections_even_after_reset():
    bus, page = MemoryBus(), Page()
    web = WebSimulation(bus, page)
    assert web.idle_marker() is None
    page.handshake()
    before = web.idle_marker()
    assert before is not None
    page.handshake()
    assert web.idle_marker() == before
    bus.publish(COMMAND, transport.encode_frame(replace(FRAME, generation=2)))
    bus.spin(.01)
    assert web.idle_marker() is None
    page.handshake()
    after = web.idle_marker()
    assert after is not None and after != before
    page.connection += 1
    page.handshake()
    assert web.idle_marker() != after


def test_web_metrics_travel_with_accepted_controls_across_generation_translation():
    bus, page = MemoryBus(), Page()
    web = WebSimulation(bus, page)
    received = []
    page.subscribe(COMMAND, lambda text: received.append(transport.decode_web_command(text)))
    page.handshake()
    page.connection += 1
    page.handshake()
    telemetry = {"metrics": {"policy_mode": 2}, "readback": {"speed": 0.3},
                 "calls": 4, "inference_ms": 0.5, "compute_ms": 3, "receipt_ms": None}
    frame = replace(FRAME, generation=web.status()["generation"])
    bus.publish(COMMAND, transport.encode_frame(FRAME, telemetry=telemetry))
    bus.publish(COMMAND, transport.encode_frame(frame, telemetry=telemetry))
    bus.spin(0.01)
    page.spin(0.01)
    assert received == [(FRAME, telemetry)]
    assert transport.decode_frame(transport.encode_frame(frame, telemetry=telemetry)) == frame
    stop = replace(frame, kind="stop", output=None, targets=(), mode="")
    assert "telemetry" not in json.loads(transport.encode_frame(stop, telemetry=telemetry))
    bad = transport.encode_frame(frame, telemetry=telemetry).replace('"policy_mode":2', '"policy_mode":1e400')
    assert transport.decode_web_command(bad) == (frame, None)


def test_relay_keeps_explicit_pause_on_rewritten_heartbeat_only():
    bus, page = MemoryBus(), Page()
    web = WebSimulation(bus, page)
    states = []
    bus.subscribe(STATE, lambda text: states.append(transport.decode_state(text)))
    page.handshake()
    page.connection += 1
    page.handshake()
    frame = replace(FRAME, generation=2)
    bus.publish(COMMAND, transport.encode_frame(frame))
    bus.spin(.01)
    paused = replace(INITIAL, session=frame.session, status="active", paused=True)
    resumed = replace(paused, sequence=1, stamp=.02, paused=False)
    page.publish(STATE, transport.encode_state(paused))
    page.publish(STATE, transport.encode_state(resumed))
    page.spin(.01)
    bus.spin(.01)
    web.check_ready()
    assert states[-2:] == [replace(state, generation=2) for state in (paused, resumed)]
    assert "paused" not in json.loads(transport.encode_state(resumed))
    broken = dict(json.loads(transport.encode_state(paused)), paused=1)
    assert not all(item.valid for item in transport.decode_state(json.dumps(broken)).inputs)


def test_relay_strips_extra_fields_shadowed_values_and_invalid_display_data():
    bus, page = MemoryBus(), Page()
    WebSimulation(bus, page)
    commands, replies = [], []
    page.subscribe(COMMAND, commands.append)
    bus.subscribe(RECEIPT, replies.append)
    page.handshake()
    telemetry = {"metrics": {}, "readback": {}, "calls": 1,
                 "inference_ms": 0.5, "compute_ms": 3, "receipt_ms": None}
    control = transport.encode_frame(FRAME, telemetry=telemetry)
    # The decoder uses the last key. Never forward the unvalidated first one.
    bus.publish(COMMAND, control.replace('"ctrl":', '"ctrl":[1e400],"ctrl":'))
    bus.spin(.01)
    receipt = Receipt(True, 1, None, 0, "sim", 1, FRAME.session, FRAME.kind)
    page.publish(RECEIPT, json.dumps({**json.loads(transport.encode_receipt(receipt)), "extra": 7}))
    page.spin(.01)
    bus.spin(.01)
    assert "1e400" not in commands[0]
    assert json.loads(commands[0]) == json.loads(control)
    assert json.loads(replies[0]) == json.loads(transport.encode_receipt(receipt))

    stop = replace(FRAME, kind="stop", output=None, mode="", expires_at=float("inf"))
    bus.publish(COMMAND, json.dumps({**json.loads(transport.encode_frame(stop)), "telemetry": telemetry}))
    bus.spin(.01)
    page.spin(.01)
    assert commands[-1] == transport.encode_frame(stop)


@pytest.mark.parametrize("extra", [{"extra": 1}, {"telemetry": {"calls": -1}}])
def test_relay_sanitizes_control_without_rejecting_its_output(extra):
    bus, page = MemoryBus(), Page()
    WebSimulation(bus, page)
    commands = []
    page.subscribe(COMMAND, commands.append)
    page.handshake()
    command = transport.encode_frame(FRAME)
    bus.publish(COMMAND, json.dumps({**json.loads(command), **extra}))
    bus.spin(.01)
    page.spin(.01)
    assert commands == [command]


def test_controls_require_the_current_clock_session_and_next_sequence():
    bus, page = MemoryBus(), Page()
    WebSimulation(bus, page)
    commands, replies = [], []
    page.subscribe(COMMAND, lambda s: commands.append(transport.decode_frame(s)))
    bus.subscribe(RECEIPT, lambda s: replies.append(transport.decode_receipt(s)))
    page.handshake()
    for frame in (replace(FRAME, expires_at=0), replace(FRAME, sequence=2),
                  FRAME, FRAME, replace(FRAME, sequence=2, session="old")):
        bus.publish(COMMAND, transport.encode_frame(frame))
    bus.spin(.01)
    page.spin(.01)
    assert commands == [FRAME]
    assert "expired" in replies[0].reason
    assert "next simulation control" in replies[1].reason
    assert "old sequence" in replies[2].reason
    assert "session mismatch" in replies[3].reason


@pytest.mark.parametrize("state_first", [False, True])
def test_relay_requires_both_an_exact_receipt_and_one_physics_period(state_first):
    bus, page = MemoryBus(), Page()
    WebSimulation(bus, page)
    commands = []
    page.subscribe(COMMAND, lambda s: commands.append(transport.decode_frame(s)))
    page.handshake()

    def send(frame):
        bus.publish(COMMAND, transport.encode_frame(frame))
        bus.spin(.01)
        page.spin(.01)

    send(FRAME)
    second = replace(FRAME, sequence=2, expires_at=0.06)
    reply = Receipt(True, 1, None, 0, "sim", 1, "session", FRAME.kind)
    state = replace(INITIAL, status="active", session="session", sequence=1, stamp=0.02)
    pair = [(RECEIPT, transport.encode_receipt(reply)), (STATE, transport.encode_state(state))]
    if state_first:
        pair.reverse()
    page.publish(RECEIPT, transport.encode_receipt(replace(reply, stamp=0.02)))
    for item, expected in zip(pair, [[FRAME], [FRAME, second]], strict=True):
        page.publish(*item)
        page.spin(.01)
        send(second)
        assert commands == expected


@pytest.mark.parametrize("sequence,stamp", [(0, 0.02), (2, 0.04), (1, 0.04)])
def test_relay_blocks_skipped_or_repeated_physics_periods(sequence, stamp):
    bus, page = MemoryBus(), Page()
    sim = WebSimulation(bus, page)
    page.handshake()
    bus.publish(COMMAND, transport.encode_frame(FRAME))
    bus.spin(.01)
    bad = replace(INITIAL, session=FRAME.session, status="active", sequence=sequence, stamp=stamp)
    page.publish(STATE, transport.encode_state(bad))
    page.spin(.01)
    with pytest.raises(Refused, match="one period"):
        sim.check_ready()
    assert sim.state.stamp == 0


def test_identity_translation_and_old_frames_cannot_cross_connections():
    bus, page = MemoryBus(), Page()
    sim = WebSimulation(bus, page)
    commands, resets, replies = [], [], []
    page.subscribe(COMMAND, lambda s: commands.append(transport.decode_frame(s)))
    page.subscribe(RESET, lambda s: resets.append(transport.decode_reset(s)))
    bus.subscribe(RECEIPT, lambda s: replies.append(transport.decode_receipt(s)))
    page.handshake()
    sim.check_ready()
    page.connection += 1
    with pytest.raises(Refused):
        sim.check_ready()
    bus.publish(COMMAND, transport.encode_frame(FRAME))
    bus.spin(0.01)
    page.handshake()
    assert not commands
    assert sim.status()["generation"] == 2
    bus.publish(RESET, transport.encode_reset(1))
    bus.publish(RESET, transport.encode_reset(2))
    bus.spin(0.01)
    page.spin(0.01)
    assert resets == [1]
    bus.publish(COMMAND, transport.encode_frame(FRAME))
    bus.spin(0.01)
    assert len(replies) == 1 and not replies[0].accepted
    bus.publish(COMMAND, transport.encode_frame(replace(FRAME, generation=2)))
    bus.spin(0.01)
    page.spin(0.01)
    assert commands == [FRAME]
    reply = Receipt(True, 1, None, 0, "sim", 1, "session", FRAME.kind)
    page.publish(RECEIPT, transport.encode_receipt(replace(reply, session="another")))
    page.publish(RECEIPT, transport.encode_receipt(reply))
    page.publish(RECEIPT, transport.encode_receipt(reply))
    page.spin(0.01)
    bus.spin(0.01)
    assert replies[1:] == [replace(reply, generation=2)]
    page.publish("omo/sim/detach", "{}")
    page.spin(0.01)
    assert not sim.status()["ready"]


def test_profile_free_handshake_requires_a_complete_simulation_model():
    bus, page = MemoryBus(), Page()
    sim = WebSimulation(bus, page)
    page.publish(INFO, transport.encode_info(AdapterInfo("sim", ("j",), {"j": Actuation(0, 0, 0)})))
    page.spin(0.01)
    with pytest.raises(Refused, match="protocol"):
        sim.check_ready()
    page.publish(INFO, transport.encode_info(BROWSER))
    page.publish(STATE, transport.encode_state(replace(INITIAL, target_id="robot")))
    page.spin(0.01)
    assert not sim.status()["ready"]
    page.publish(STATE, transport.encode_state(replace(INITIAL, qpos=None, qvel=None)))
    page.spin(0.01)
    with pytest.raises(Refused, match="incomplete"):
        sim.check_ready()


def test_only_loopback_and_bounded_reports(tmp_path):
    with pytest.raises(OmoError, match="loopback"):
        run(("0.0.0.0", 8766), local=True)
    path = tmp_path / "diagnostic.json"
    path.write_text(json.dumps({"action": "inspect", "output_enabled": False, "device_id": "private",
                                "samples": [{"sensitive": "values"}], "quality": {"pairs": 1}}))
    view = _inspection(path)
    assert view["sample_count"] == 1
    assert "samples" not in view and "device_id" not in view
    path.write_text('{"action":"inspect", "output_enabled":true}')
    with pytest.raises(OmoError):
        _inspection(path)
    path.write_text(json.dumps({"action": "inspect", "output_enabled": False,
                                "differences": ["x" * (128 * 1024)]}))
    with pytest.raises(OmoError, match="summary exceeds"):
        _inspection(path)


@pytest.mark.parametrize("bad", [
    replace(INITIAL, inputs=()),
    replace(INITIAL, inputs=INITIAL.inputs * 2),
    replace(INITIAL, qpos=(0.5,)),
    replace(INITIAL, qvel=(0.1,)),
    replace(INITIAL, qpos=(0.5,), joints=(JointSample("j", 0.5, 0, 0),)),
])
def test_invalid_state_blocks_start_and_reaches_running_host(bad):
    bus, page = MemoryBus(), Page()
    sim = WebSimulation(bus, page)
    received = []
    bus.subscribe(STATE, lambda text: received.append(transport.decode_state(text)))
    page.handshake()
    page.publish(STATE, transport.encode_state(bad))
    page.spin(0.01)
    bus.spin(0.01)
    with pytest.raises(Refused):
        sim.check_ready()
    assert any(not item.valid for item in received[-1].inputs)


def test_oversize_expanded_state_faults_the_host_and_keeps_the_stop_clock(monkeypatch):
    bus, page = wire.WireBus(), Page()
    sim = WebSimulation(bus, page)
    timing = HilTiming()
    sim.set_timing(timing)
    commands, samples = [], []
    page.subscribe(COMMAND, lambda text: commands.append(transport.decode_frame(text)))
    bus.subscribe(STATE, lambda text: samples.append(transport.decode_state(text)))
    # Both browser messages fit separately. The second reuses the first slot.
    initial = replace(INITIAL, sensors={"camera": (bytes(512), bytes(4))})
    active = replace(initial, status="active", session=FRAME.session, sequence=1, stamp=.02,
                     sensors={"camera": (bytes(512), bytes(512))})
    document = json.loads(transport.encode_state(active))
    document["sensors"]["camera"][0] = None
    update = json.dumps(document)
    monkeypatch.setattr(wire, "MAX_FRAME", 1200)
    wire.encode(STATE, update)
    page.publish(INFO, transport.encode_info(BROWSER))
    page.publish(STATE, transport.encode_state(initial))
    page.spin(.01)
    bus.spin(.01)
    sim.check_ready()

    bus.publish(COMMAND, transport.encode_frame(FRAME))
    bus.spin(.01)
    reply = Receipt(True, 1, None, 0, "sim", 1, FRAME.session, FRAME.kind)
    page.publish(RECEIPT, transport.encode_receipt(reply))
    page.publish(STATE, update)
    page.spin(.01)
    bus.spin(.01)
    with pytest.raises(Refused, match="simulation state too large"):
        sim.check_ready()
    row, = timing.rows
    assert row.status == "fault" and row.period_ms is None and row.receipt_ms is not None
    fault = samples[-1]
    assert fault == sim.state and fault.status == "fault" and fault.sensors is None
    assert fault.inputs == (InputStatus(transport.UNREADABLE, False),)
    assert (fault.sequence, fault.stamp, fault.session) == (1, .02, FRAME.session)
    bus.publish(COMMAND, transport.encode_frame(replace(FRAME, sequence=2)))
    bus.spin(.01)
    stop = replace(FRAME, kind="stop", output=None, mode="", expires_at=float("inf"))
    bus.publish(COMMAND, transport.encode_frame(stop))
    bus.spin(.01)
    page.spin(.01)
    assert commands == [FRAME, stop]
    page.publish(RECEIPT, transport.encode_receipt(replace(reply, stamp=.02, kind="stop")))
    page.spin(.01)
    page.handshake()
    sim.check_ready()
    bus.close()


@pytest.mark.parametrize("accepted", [False, True])
def test_stop_supersedes_control_and_only_confirmed_stop_permits_reset(accepted):
    bus, page = MemoryBus(), Page()
    sim = WebSimulation(bus, page)
    commands, resets = [], []
    page.subscribe(COMMAND, lambda s: commands.append(transport.decode_frame(s)))
    page.subscribe(RESET, resets.append)
    page.handshake()
    stop = replace(FRAME, kind="stop", output=None, mode="", targets=(), expires_at=float("inf"))
    for frame in (FRAME, replace(FRAME, sequence=2), stop, replace(FRAME, sequence=3)):
        bus.publish(COMMAND, transport.encode_frame(frame))
    bus.publish(RESET, transport.encode_reset(1))
    bus.spin(0.01)
    page.spin(0.01)
    assert commands == [FRAME, stop] and not resets
    with pytest.raises(Refused, match="unconfirmed"):
        sim.check_ready()
    for kind in ("control", "stop"):
        reply = Receipt(accepted, 1, None, 0, "sim", 1, "session", kind)
        page.publish(RECEIPT, transport.encode_receipt(reply))
        page.spin(0.01)
        assert sim.status()["ready"] == (accepted and kind == "stop")
    bus.publish(COMMAND, transport.encode_frame(replace(FRAME, sequence=4)))
    bus.publish(RESET, transport.encode_reset(1))
    bus.spin(0.01)
    page.spin(0.01)
    assert commands == [FRAME, stop] and bool(resets) == accepted


@pytest.mark.parametrize("modes", [("effort", "position_pd"), ("mujoco_ctrl",), ("substep_pd",)])
def test_web_hil_rejects_joint_command_modes(modes):
    page = Page()
    sim = WebSimulation(MemoryBus(), page)
    page.publish(INFO, transport.encode_info(replace(BROWSER, modes=modes)))
    page.spin(0.01)
    with pytest.raises(Refused, match="BotLab project outputs"):
        sim.check_ready()


@pytest.mark.parametrize("raw", [True, False])
def test_project_outputs_cross_the_web_node_unchanged(tmp_path, raw):
    from contextlib import closing

    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    from omo.botlab_project import CompiledProject
    from omo.contract import MODES, Gate, check_frame
    from omo.sim import SimAdapter
    from tests.omo.conftest import ARM_CONTROLLER, browser_info, browser_state, write_arm_project

    # Test both raw motor commands and project PD. In ordinary simulation the
    # MJCF, not an extra host-side gate, limits what reaches the joint.
    source = ARM_CONTROLLER.replace("target=", "control=") if raw else ARM_CONTROLLER
    path = write_arm_project(tmp_path / "arm", target=(1.5, -2.0),
                             ctrlrange=' ctrlrange="-0.5 0.5"', controller=source)
    page, bus = Page(), MemoryBus()
    web = WebSimulation(bus, page)
    seen = []
    page.subscribe(COMMAND, lambda text: seen.append(transport.decode_frame(text)))
    with closing(CompiledProject(path)) as project:
        adapter = SimAdapter(project.physics.model, project.physics.data)
        info = browser_info(adapter.model)
        page.publish(INFO, transport.encode_info(info))
        page.publish(STATE, transport.encode_state(browser_state(adapter.snapshot())))
        page.spin(0.01)
        web.check_ready()
        project.prepare(web.info)
        project.reset()
        result = project.compute(web.state, simulation=True)
        frame = project.output.frame(web.state, result, session="test", sequence=1, validity_s=0.04)
        assert frame.mode == "botlab" and frame.targets == ()
        if raw:
            assert frame.output == {"ctrl": [1.5, -2.0]}
        else:
            pd = frame.output["substepPd"]
            assert pd["target"] == [1.5, -2.0]
            assert [pd[k][0] for k in ("kps", "kds", "effortMin", "effortMax")] == [10, 0.5, -5, 5]
        hardware = Gate("sim", frame.generation, MODES, adapter.limits)
        assert "not supported" in check_frame(frame, hardware, now=0)
        bus.publish(COMMAND, transport.encode_frame(frame))
        bus.spin(0.01)
        page.spin(0.01)
        assert seen == [frame]
