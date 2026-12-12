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
    Effort,
    InputStatus,
    JointSample,
    Receipt,
    RobotState,
)
from omo.manage import Refused
from omo.ros.serve import _inspection, run
from omo.web_sim import WebSimulation

INFO_V2 = AdapterInfo("sim", ("j",), {"j": Actuation(0, 0, 0)}, 2, 0.02, 0.005, ("effort",))
INITIAL = RobotState("sim", 1, 0, 0, "idle", (JointSample("j", 0, 0, 0),),
                     (InputStatus("joint_state", True),),
                     qpos=(0.0,), qvel=(0.0,))
FRAME = CommandFrame("sim", 1, "session", "c", "task", 1, 0.04,
                     mode="effort", targets=(("j", Effort(0.0)),))


class Page(MemoryBus):
    connected = True
    connection = 1

    def handshake(self):
        self.publish(INFO, transport.encode_info(INFO_V2))
        self.publish(STATE, transport.encode_state(INITIAL))
        self.spin(0.01)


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
