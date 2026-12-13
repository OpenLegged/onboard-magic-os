"""Web HIL registers the running project's command bindings and observation fields on reset."""

import json
import struct
from contextlib import closing
from dataclasses import replace

import pytest

from omo import transport
from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, INFO, RESET, STATE, MemoryBus
from omo.contract import MUJOCO_CTRL
from omo.host import STANDBY, ControlHost
from omo.remote import RemoteAdapter
from omo.sim import SimAdapter
from omo.sim.node import SimNode
from omo.web_sim import WebSimulation
from tests.omo.conftest import ARM_CONTROLLER, browser_info, browser_state, write_arm_project
from tests.omo.test_web_sim import Page

NODE = {"id": "commands", "type": "obs-commands", "data": {"commandMode": "keyboard"}}
PLAN = {"owner": None, "nodes": [NODE]}
PROJECT = {"fields": ["site_xpos"], "plans": [PLAN]}


def test_web_reset_forwards_only_current_subscription_with_page_generation():
    bus, page = MemoryBus(), Page()
    web = WebSimulation(bus, page)
    resets = []
    page.subscribe(RESET, lambda text: resets.append(json.loads(text)))
    page.handshake()
    page.connection += 1
    page.handshake()
    assert web.status()["generation"] == 2
    for generation in (1, 2, 3):
        bus.publish(RESET, transport.encode_reset(generation, project=PROJECT))
    bus.spin(0.01)
    page.spin(0.01)
    assert resets == [{"generation": 1, "project": PROJECT}]
    assert transport.decode_web_reset(transport.encode_reset(1)) == (1, None)
    assert transport.decode_reset(transport.encode_reset(1, project=PROJECT)) is None


@pytest.mark.parametrize("bad", [
    {"generation": True}, {"generation": -1}, {"generation": 1, "extra": True},
    {"generation": 1, "project": None},
    {"generation": 1, "project": {**PROJECT, "more": 1}},
    {"generation": 1, "project": {**PROJECT, "fields": ["other"]}},
    {"generation": 1, "project": {**PROJECT, "fields": ["ctrl", "ctrl"]}},
    {"generation": 1, "project": {**PROJECT, "robot": {"nq": 6, "nv": False}}},
    {"generation": 1, "project": {**PROJECT, "robot": {"nq": 6}}},
    {"generation": 1, "project": {**PROJECT, "plans": [{"owner": "", "nodes": []}]}},
    {"generation": 1, "project": {**PROJECT, "plans": [PLAN, {"owner": "other", "nodes": []}]}},
    {"generation": 1, "project": {**PROJECT, "plans": [{"owner": "one", "nodes": []}] * 2}},
    {"generation": 1, "project": {**PROJECT, "plans": [{**PLAN, "owner": key} for key in ("a", "b")]}},
    {"generation": 1, "project": {**PROJECT, "plans": [{**PLAN, "nodes": [{**NODE, "type": "reset"}]}]}},
])
def test_bad_subscriptions_cannot_reset_the_page(bad):
    assert transport.decode_web_reset(json.dumps(bad)) is None


def test_nonfinite_input_binding_cannot_break_the_bridge():
    text = transport.encode_reset(1, project=PROJECT).replace('"keyboard"', "1e400")
    assert transport.decode_web_reset(text) is None


@pytest.mark.parametrize("subscribed", [True, False])
def test_remote_host_subscribes_before_requiring_extra_fields_on_the_first_sample(tmp_path, subscribed, monkeypatch):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    source = ARM_CONTROLLER.replace("constant, project", "concat, project").replace(
        "target=constant({target!r}).action()",
        'control=concat([robot.commands(keyboard={{"mappings": [{{"key": "KeyX", "value": 1}}]}}), '
        'robot.mujoco("site.xpos.all", 3).at(0)]).action()',
    )
    folder = write_arm_project(tmp_path / "arm", controller=source)
    xml = folder / "robot.xml"
    xml.write_text(xml.read_text().replace("<worldbody>", '<worldbody><site pos="0.75 0 0"/>'))
    page, bus = Page(), MemoryBus()
    web = WebSimulation(bus, page)
    resets, commands = [], []
    page.subscribe(COMMAND, commands.append)
    with closing(CompiledProject(folder)) as model:
        sim = SimAdapter(model.physics.model, model.physics.data)
        info = browser_info(sim.model, extra_qpos=7, extra_qvel=6)

        def describe(project=None):
            page.publish(INFO, transport.encode_info(info))
            sample = browser_state(sim.snapshot())
            if project is None:
                # Before subscription the page also has a scene free joint.
                sample = replace(sample, qpos=sample.qpos + (0.,) * 7, qvel=sample.qvel + (0.,) * 6)
            elif subscribed:
                node, = project["sensors"]
                sample = replace(sample, sensors={node["id"]: (struct.pack("<3f", 0.75, 0, 0),)})
            page.publish(STATE, transport.encode_state(sample))

        def reset(text):
            request = json.loads(text)
            resets.append(request)
            assert request["generation"] == sim.generation
            sim.reset()
            describe(request["project"])

        page.subscribe(RESET, reset)
        bus.every(0.005, lambda: page.spin(0.005))
        describe()
        adapter = RemoteAdapter(bus)
        web.check_ready()
        if not subscribed:
            with pytest.raises(AdapterError, match="expected sensor samples"):
                ControlHost(folder, adapter=adapter)
            assert len(resets) == 1 and not commands
            return
        with ControlHost(folder, adapter=adapter) as host:
            assert host.state == STANDBY
            def unexpected_reset(*args):
                pytest.fail("only the page should reset simulation physics")

            monkeypatch.setattr(host.project.physics, "reset", unexpected_reset)
            host.reset()
            assert [r["generation"] for r in resets] == [1, 2]
            subscription = resets[0]["project"]
            assert subscription == resets[1]["project"]
            assert subscription["fields"] == []
            assert subscription["robot"] == {"nq": 2, "nv": 2}
            sensor, = subscription["sensors"]
            assert sensor["type"] == "obs-mujoco-query" and sensor["dims"] == [3]
            assert sensor["data"]["query"] == "site.xpos.all"
            plan, = subscription["plans"]
            assert plan["owner"] is None
            node, = plan["nodes"]
            assert (node["id"], node["type"]) == ("commands", "obs-commands")
            assert "KeyX" in json.dumps(node["data"])
            sample = replace(adapter.state(), controls=({"type": "keys", "pressed": ["KeyX"]},))
            assert list(host.project.compute(sample, simulation=True).control) == [1, 0.75]


def test_remote_native_sim_node_keeps_a_generation_only_reset(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    folder = write_arm_project(tmp_path / "arm", controller=ARM_CONTROLLER.replace("target=", "control="))
    xml = folder / "robot.xml"
    xml.write_text(xml.read_text().replace("<motor ", '<position kp="0.55" ctrlrange="-10 10" '))
    bus, resets = MemoryBus(), []
    bus.subscribe(RESET, lambda text: resets.append(json.loads(text)))
    with closing(CompiledProject(folder)) as model:
        node = SimNode(bus, model)
        assert node.adapter.modes == (MUJOCO_CTRL,)
        with ControlHost(folder, adapter=RemoteAdapter(bus)) as host:
            assert host.state == STANDBY
            assert resets == [{"generation": 1}]
