"""Browser RGBD and terrain samples reach real SDK observation nodes without local rendering."""

import json
import struct
from contextlib import closing
from dataclasses import replace

import pytest

from omo import transport
from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, INFO, RESET, STATE, MemoryBus
from omo.contract import ACTIVE, InputStatus
from omo.sim import SimAdapter
from omo.web_sim import WebSimulation
from tests.omo.conftest import browser_info, browser_state, write_arm_project
from tests.omo.test_web_sim import INITIAL, Page

CONTROLLER = '''from botlab import PolicyController, Robot, Sensor, concat, project

project("Arm sensors", control_hz=50, physics_hz=200)
robot = Robot("robot.xml", config={config!r})
front = Sensor(robot, name="Front", config={{"outputMode": "rgbd", "width": 2, "height": 1}})
down = Sensor(robot, name="Down", config={{"outputMode": "depth", "width": 2, "height": 1}})

def create_controller(sim):
    floor = robot.height_scan([(0, 0), (0.25, -0.5)], body="root", frame="world")
    frame = down.depth_frame(max_age=2)
    control = concat([
        front.rgb().at(4) + front.depth().at(0) + floor.at(1),
        frame.data.at(1) + frame.age_steps,
    ])
    return PolicyController(robot, control=control.action())
'''


def floats(*values):
    return struct.pack(f"<{len(values)}f", *values)


@pytest.fixture
def arm(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    directory = write_arm_project(tmp_path / "arm", controller=CONTROLLER)
    with closing(CompiledProject(directory)) as project:
        sim = SimAdapter(project.physics.model, project.physics.data)
        info = browser_info(sim.model)
        project.prepare(info)
        project.reset(reset_physics=False)
        subscription = project.web_subscription()
        fields = subscription["sensors"]
        by_mode = {node["data"].get("outputMode", node["type"]): node for node in fields}
        front, down, floor = (by_mode[key] for key in ("rgbd", "depth", "obs-height-scan"))
        assert len(fields) == 3
        assert front["dims"] == [6, 2]
        assert down["dims"] == [2, 1]
        assert down["data"]["includeAgeSteps"] and down["data"]["maxAgeSteps"] == 2
        assert floor["dims"] == [2] and floor["data"]["points"] == [0, 0, 0.25, -0.5]
        samples = {
            front["id"]: (floats(0, 1, 0, 0, 0.25, 1), floats(0.5, 1)),
            down["id"]: (floats(0, 0.125), floats(2)),
            floor["id"]: (floats(-1, -0.25),),
        }
        yield project, info, replace(browser_state(sim.snapshot(fields=subscription["fields"])), sensors=samples), by_mode


@pytest.mark.parametrize("reconnect", [False, True])
def test_browser_subscription_and_deltas_reach_the_graph_as_complete_samples(arm, monkeypatch, reconnect):
    project, info, first, nodes = arm
    page, bus = Page(), MemoryBus()
    web = WebSimulation(bus, page)
    resets, received = [], []
    page.subscribe(RESET, lambda text: resets.append(transport.decode_web_reset(text)))
    # A subscriber may miss earlier states, so each message must decode on its own.
    bus.subscribe(STATE, lambda text: received.append(transport.decode_state(text)))
    page.publish(INFO, transport.encode_info(info))
    page.publish(STATE, transport.encode_state(replace(first, sensors=None)))
    page.spin(0.01)
    web.check_ready()
    subscription = project.web_subscription()
    bus.publish(RESET, transport.encode_reset(first.generation, project=subscription))
    bus.spin(0.01)
    page.spin(0.01)
    assert resets == [(first.generation, subscription)]
    # A new tab may start its generation at one again. The page's ordered
    # delta stream still uses its own generation after the bridge remaps it.
    generation = first.generation + 1
    if reconnect:
        page.connection += 1
    else:
        first = replace(first, generation=generation)
    page.publish(INFO, transport.encode_info(info))
    page.publish(STATE, transport.encode_state(first))
    page.spin(0.01)
    bus.spin(0.01)
    web.check_ready()
    assert received[-1] == replace(first, generation=generation)

    def forbidden(*args, **kwargs):
        pytest.fail("the controller must not render or cast terrain rays locally")

    import mujoco

    monkeypatch.setattr(mujoco, "Renderer", forbidden)
    monkeypatch.setattr(mujoco, "mj_ray", forbidden)
    result = project.compute(received[-1], simulation=True)
    assert list(result.control) == [0.5, 2.125]
    frame = project.output.frame(received[-1], result, session="test", sequence=1, validity_s=0.04)
    bus.publish(COMMAND, transport.encode_frame(frame))
    bus.spin(0.01)

    down = nodes["depth"]["id"]
    front = nodes["rgbd"]["id"]
    second = replace(first, session=frame.session, status=ACTIVE, sequence=1, stamp=0.02, sensors={
        **first.sensors,
        front: (first.sensors[front][0], floats(0.75, 1)),
        down: (first.sensors[down][0], floats(0)),
    })
    delta = json.loads(transport.encode_state(second))
    for slots in delta["sensors"].values():
        slots[0] = None
    page.publish(STATE, json.dumps(delta))
    page.spin(0.01)
    bus.spin(0.01)
    web.check_ready()
    assert received[-1] == replace(second, generation=generation)
    assert list(project.compute(received[-1], simulation=True).control) == [0.75, 0.125]


def test_incomplete_or_corrupt_samples_are_rejected_before_computation(arm):
    project, _, first, nodes = arm
    front = nodes["rgbd"]["id"]
    down = nodes["depth"]["id"]
    floor = nodes["obs-height-scan"]["id"]
    samples = first.sensors
    for bad, message in [
        (None, "expected sensor samples"),
        ({front: samples[front]}, "expected sensor samples"),
        ({**samples, "extra": samples[front]}, "expected sensor samples"),
        ({**samples, front: samples[front][:1]}, "wrong number"),
        ({**samples, front: samples[front][::-1]}, "requires 6 floats"),
        ({**samples, floor: (floats(0),)}, "requires 2 floats"),
        ({**samples, floor: (floats(0, float("nan")),)}, "non-finite"),
        ({**samples, down: (samples[down][0], floats(3))}, "invalid frame age"),
        ({**samples, down: (samples[down][0], floats(0.5))}, "invalid frame age"),
    ]:
        state = transport.decode_state(transport.encode_state(replace(first, sensors=bad)))
        with pytest.raises(AdapterError, match=message):
            project.compute(state, simulation=True)
    with pytest.raises(AdapterError, match="require a simulation state"):
        project.compute(first, simulation=False)
    assert project.compute(first, simulation=True).frame.index == 0


def test_sensor_delta_is_scoped_to_the_previous_valid_state_of_this_generation():
    prior = replace(INITIAL, sequence=3, sensors={"camera": (floats(0.25),)})
    doc = json.loads(transport.encode_state(prior))
    doc["sensors"]["camera"][0] = None
    text = json.dumps(doc)
    assert transport.decode_state(text, previous=prior) == prior
    for previous in (None, INITIAL, replace(prior, generation=2), replace(prior, target_id="another"),
                     replace(prior, sequence=4), replace(prior, inputs=(InputStatus("joint_state", False),))):
        bad = transport.decode_state(text, previous=previous)
        assert bad.sensors is None and InputStatus(transport.UNREADABLE, False) in bad.inputs


def test_sensor_requests_need_unique_ids_and_positive_output_dimensions(arm):
    project, _, _, nodes = arm
    request = project.web_subscription()
    camera = nodes["rgbd"]
    for invalid in ([], [camera, camera], [{**camera, "type": "unknown"}], [{**camera, "data": []}],
                    [{**camera, "dims": []}], [{**camera, "dims": [True]}], [{**camera, "dims": [6, 0]}]):
        text = transport.encode_reset(1, project={**request, "sensors": invalid})
        assert transport.decode_web_reset(text) is None


@pytest.mark.parametrize("sensors", [None, {}, {"": ["AAAAAA=="]}, {"cam": []},
                                     {"cam": [1]}, {"cam": ["???"]}, {"cam": ["AQI="]}])
def test_unreadable_sensor_payload_invalidates_the_state(sensors):
    doc = json.loads(transport.encode_state(INITIAL))
    bad = transport.decode_state(json.dumps({**doc, "sensors": sensors}))
    assert bad.sensors is None and InputStatus(transport.UNREADABLE, False) in bad.inputs
