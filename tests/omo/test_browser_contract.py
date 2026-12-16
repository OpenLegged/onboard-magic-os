"""Conformance between the controller API and the browser simulation wire."""
import json
import os
from contextlib import closing
from dataclasses import replace
from pathlib import Path

import pytest

from omo import transport
from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.contract import BOTLAB, IDLE, MODES, Gate, InputStatus, RobotState, check_frame
from tests.omo.conftest import ARM_CONTROLLER, CUSTOM_CONTROLLER, browser_info, write_arm_project

FIXTURE = Path(__file__).parents[1] / "fixtures/omo-controller.json"


def test_browser_contract_matches_the_engine_checkout():
    root = FIXTURE.parents[2]
    checkout = os.getenv("BOTLAB_CHECKOUT") or os.getenv("BOTLAB_ENGINE_REPO")
    engine = Path(checkout) if checkout else root.parent / "BotLab"
    if not engine.is_dir() and not checkout and os.getenv("BOTLAB_REQUIRE_ENGINE_REPO") != "1":
        pytest.skip("Run with BOTLAB_ENGINE_REPO to compare the live SDK and wire contract")
    golden = engine / "src/domain/hil/golden/omo-controller.json"
    assert json.loads(golden.read_text()) == json.loads(FIXTURE.read_text())
    processors = engine / "src/domain/python/golden/processors.json"
    assert processors.read_bytes() == FIXTURE.with_name("processors.json").read_bytes(), (
        "Refresh the native processor fixture after regenerating BotLab's TypeScript traces"
    )


def test_browser_and_host_exchange_the_same_mixed_step():
    messages = json.loads(FIXTURE.read_text())
    info = transport.decode_info(json.dumps(messages["info"]))
    state = transport.decode_state(json.dumps(messages["state"]))
    frame, metrics = transport.decode_web_command(json.dumps(messages["command"]))
    generation, project = transport.decode_web_reset(json.dumps(messages["reset"]))
    assert not info.actuation and not info.joints and info.limits is None
    assert not state.joints and all(i.valid for i in state.inputs)
    assert info.web_hil and info.modes == (BOTLAB,)
    gate = Gate(info.target_id, generation, info.modes, {}, dimensions=info.dimensions)
    assert check_frame(frame, gate, now=state.stamp) is None
    assert check_frame(frame, replace(gate, modes=MODES), now=0)
    assert json.loads(transport.encode_info(info)) == messages["info"]
    assert json.loads(transport.encode_reset(generation, project=project)) == messages["reset"]
    assert json.loads(transport.encode_frame(frame, telemetry=metrics)) == messages["command"]


@pytest.mark.parametrize("change", [
    {"ctrlIndices": [0.5]}, {"ctrlIndices": [True]}, {"qposIndices": [-1]}, {"qvelIndices": [2]},
    {"target": [float("inf")]}, {"effortMin": [5]}, {"kps": []}, {"joint": ["hip"]},
])
def test_browser_rejects_a_whole_invalid_step(change):
    sample = json.loads(FIXTURE.read_text())
    frame, _ = transport.decode_web_command(json.dumps(sample["command"]))
    gate = Gate("sim", 1, (BOTLAB,), {}, dimensions=sample["info"]["dimensions"])
    frame.output["substepPd"].update(change)
    assert check_frame(frame, gate, now=0)


@pytest.mark.parametrize("nu", [0, 1])
def test_empty_ctrl_matches_only_a_passive_model(nu):
    sample = json.loads(FIXTURE.read_text())
    frame = replace(transport.decode_frame(json.dumps(sample["command"])), output={"ctrl": []})
    gate = Gate("sim", 1, (BOTLAB,), {}, dimensions={"nq": 0, "nv": 0, "nu": nu})
    assert (check_frame(frame, gate, now=0) is None) == (nu == 0)


@pytest.mark.parametrize("kind", ["callback", "modifier", "duplicate", "tendon", "servo", "ball"])
def test_web_project_does_not_enter_the_joint_adapter(tmp_path, monkeypatch, kind):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    from botlab import ControllerOutput
    from omo.sim import mujoco_adapter

    source = ARM_CONTROLLER.replace("target=constant", "control=constant")
    if kind == "callback":
        source = CUSTOM_CONTROLLER.replace("return [0.0, 0.0]", '''
        assert robot.key_pressed("KeyW")
        assert observation["scene_qpos"] == observation["qpos"] == observation["robot_qpos"]
        assert observation["scene_qvel"] == observation["qvel"] == observation["robot_qvel"]
        return [observation["joint_position"][0], observation["joint_torque"][1]]''')
    if kind == "modifier":
        source = source.replace(".action()", ".action(modify=lambda values, frame: [v+1 for v in values])")
    folder = write_arm_project(tmp_path / "project", controller=source)
    path = folder / "robot.xml"
    xml = path.read_text()
    if kind == "duplicate":
        xml = xml.replace('<motor joint="joint1"', '<motor joint="joint0"')
    elif kind == "tendon":
        xml = xml.replace('<actuator>', '<tendon><fixed name="t"><joint joint="joint0" coef="1"/></fixed></tendon><actuator>')
        xml = xml.replace('<motor joint="joint0"', '<motor tendon="t"')
    elif kind == "servo":
        xml = xml.replace('<motor ', '<position kp="4" ')
    elif kind == "ball":
        xml = xml.replace('name="joint0" axis="0 1 0"', 'name="joint0" type="ball"')
    path.write_text(xml)

    def forbidden(*args):
        pytest.fail("browser HIL must not inspect joint drives or advance local physics")

    monkeypatch.setattr(mujoco_adapter, "read_joints", forbidden)
    with closing(CompiledProject(folder)) as project:
        model, data = project.physics.model, project.physics.data
        project.prepare(browser_info(model))
        project.reset(reset_physics=False)
        monkeypatch.setattr(project.physics, "step_substeps", forbidden)
        qpos = list(data.qpos)
        if kind != "ball":
            qpos[0] = 0.375
        state = RobotState("sim", 1, 0, 0., IDLE, (), (InputStatus("simulation", True),),
                           qpos=tuple(qpos), qvel=tuple(data.qvel),
                           sim_data={"ctrl": (0., 0.), "actuator_force": (1., 2.)},
                           controls=({"type": "keys", "pressed": ["KeyW"]},))
        result = project.compute(state, simulation=True)
        assert isinstance(result, ControllerOutput)
        command = project.output.frame(state, result, session="run", sequence=1, validity_s=.04)
        assert not command.targets
        expected = {"callback": [.375, 2.], "modifier": [1.2, .7]}.get(kind, [.2, -.3])
        assert command.output["ctrl"] == pytest.approx(expected)
        if kind == "callback":
            # A controller callback must never see just a prefix of the browser scene.
            with pytest.raises(AdapterError, match="full scene"):
                project.prepare(browser_info(model, extra_qpos=7, extra_qvel=6))
            assert project.web_subscription()["plans"] == []
            _, report = transport.decode_web_command(transport.encode_frame(
                command, telemetry={**project.telemetry(), "compute_ms": 1.}))
            assert report["claimedKeys"] == ["KeyW"]
        with pytest.raises(AdapterError, match="dimensions"):
            project.prepare(replace(browser_info(model), dimensions={"nq": model.nq, "nv": model.nv, "nu": 3}))
