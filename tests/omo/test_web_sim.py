"""Simulation protocol boundary tests. No ROS installation, robot or web UI required."""

import json
from dataclasses import replace

import pytest

from omo import transport
from omo._errors import OmoError
from omo.bus import COMMAND, INFO, RECEIPT, RESET, STATE, MemoryBus
from omo.contract import (
    Actuation,
    AdapterInfo,
    CommandFrame,
    InputStatus,
    JointSample,
    MujocoCtrl,
    Receipt,
    RobotState,
)
from omo.manage import Refused
from omo.ros.serve import _inspection, run
from omo.web_sim import WebSimulation

INFO_V2 = AdapterInfo("sim", ("j",), {"j": Actuation(0, 0, 0)}, 2, 0.02, 0.005, ("mujoco_ctrl", "substep_pd"))
INITIAL = RobotState("sim", 1, 0, 0, "idle", (JointSample("j", 0, 0, 0),),
                     (InputStatus("joint_state", True),),
                     qpos=(0.0,), qvel=(0.0,))
FRAME = CommandFrame("sim", 1, "session", "c", "task", 1, 0.04,
                     mode="mujoco_ctrl", targets=(("j", MujocoCtrl(0.0)),))


class Page(MemoryBus):
    connected = True
    connection = 1

    def handshake(self):
        self.publish(INFO, transport.encode_info(INFO_V2))
        self.publish(STATE, transport.encode_state(INITIAL))
        self.spin(0.01)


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
    stop = replace(frame, kind="stop", targets=(), mode="")
    assert "telemetry" not in json.loads(transport.encode_frame(stop, telemetry=telemetry))
    bad = transport.encode_frame(frame, telemetry=telemetry).replace('"policy_mode":2', '"policy_mode":1e400')
    assert transport.decode_web_command(bad) == (frame, None)


def test_late_project_action_reaches_browser_but_cannot_override_session_or_sequence():
    from omo.contract import Gate, JointLimits, check_frame

    bus, page = MemoryBus(), Page()
    WebSimulation(bus, page)
    commands, replies = [], []
    page.subscribe(COMMAND, lambda s: commands.append(transport.decode_frame(s)))
    bus.subscribe(RECEIPT, lambda s: replies.append(transport.decode_receipt(s)))
    page.handshake()
    page.publish(STATE, transport.encode_state(replace(INITIAL, stamp=3, sequence=150)))
    page.spin(.01)
    for frame in (FRAME, FRAME, replace(FRAME, sequence=2, session="old")):
        bus.publish(COMMAND, transport.encode_frame(frame))
    bus.spin(.01)
    page.spin(.01)
    assert commands == [FRAME]
    assert "old sequence" in replies[0].reason
    assert "session mismatch" in replies[1].reason

    gate = Gate("sim", 1, INFO_V2.modes, {"j": JointLimits()})
    assert "expired" in check_frame(FRAME, gate, now=3)
    assert check_frame(FRAME, replace(gate, modes=("mujoco_ctrl",)), now=None) == "missing adapter clock"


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
    page.publish(INFO, transport.encode_info(replace(INFO_V2, protocol=1)))
    page.spin(0.01)
    with pytest.raises(Refused, match="protocol"):
        sim.check_ready()
    page.publish(INFO, transport.encode_info(INFO_V2))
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


@pytest.mark.parametrize("accepted", [False, True])
def test_stop_supersedes_control_and_only_confirmed_stop_permits_reset(accepted):
    bus, page = MemoryBus(), Page()
    sim = WebSimulation(bus, page)
    commands, resets = [], []
    page.subscribe(COMMAND, lambda s: commands.append(transport.decode_frame(s)))
    page.subscribe(RESET, resets.append)
    page.handshake()
    stop = replace(FRAME, kind="stop", mode="", targets=(), expires_at=float("inf"))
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
def test_web_hil_requires_both_project_output_modes(modes):
    page = Page()
    sim = WebSimulation(MemoryBus(), page)
    page.publish(INFO, transport.encode_info(replace(INFO_V2, modes=modes)))
    page.spin(0.01)
    with pytest.raises(Refused, match="BotLab project outputs"):
        sim.check_ready()


@pytest.mark.parametrize("raw", [True, False])
def test_project_outputs_cross_the_web_node_unchanged(tmp_path, raw):
    from contextlib import closing

    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    from omo.botlab_project import CompiledProject
    from omo.contract import MODES, PROJECT_MODES, Gate, SubstepPd, check_frame
    from omo.sim import SimAdapter
    from tests.omo.conftest import ARM_CONTROLLER, write_arm_project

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
        info = AdapterInfo("sim", adapter.joints, adapter.actuation, 2, 0.02, 0.005,
                           PROJECT_MODES, adapter.limits)
        page.publish(INFO, transport.encode_info(info))
        page.publish(STATE, transport.encode_state(adapter.snapshot()))
        page.spin(0.01)
        web.check_ready()
        project.prepare(web.info)
        project.reset()
        result = project.compute(web.state, simulation=True)
        frame = project.output.frame(web.state, result, session="test", sequence=1, validity_s=0.04)
        expected = MujocoCtrl(1.5) if raw else SubstepPd(1.5, 10, 0.5, -5, 5)
        assert frame.targets[0] == ("joint0", expected)
        hardware = Gate("sim", frame.generation, MODES, adapter.limits)
        assert "not supported" in check_frame(frame, hardware, now=0)
        bus.publish(COMMAND, transport.encode_frame(frame))
        bus.spin(0.01)
        page.spin(0.01)
        assert seen == [frame]
