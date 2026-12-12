"""The simulation owner's MuJoCo buffers survive transport and graph evaluation."""
import json
from contextlib import closing
from dataclasses import replace

import pytest

from omo import transport
from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.bus import INFO, STATE, MemoryBus
from omo.contract import (
    IDLE,
    PROJECT_MODES,
    SIM_DATA_CORE,
    Actuation,
    AdapterInfo,
    InputStatus,
    JointSample,
    RobotState,
)
from omo.manage import Refused
from omo.sim import SimAdapter
from omo.web_sim import WebSimulation
from tests.omo.conftest import ARM_CONTROLLER, write_arm_project

DESCRIPTION = AdapterInfo("sim", ("j",), {"j": Actuation(0, 0, 0)},
                          2, 0.02, 0.005, PROJECT_MODES)
SAMPLE = RobotState("sim", 1, 0, 0.0, IDLE, (JointSample("j", 0.0, 0.0, -0.12),),
                    (InputStatus("joint_state", True),), qpos=(0.0,), qvel=(0.0,),
                    sim_data={"sensordata": (0.1, -0.2, 0.3), "ctrl": (0.57,), "xquat": (1.0, 0.0, 0.0, 0.0)})


def test_optional_buffers_round_trip_only_on_complete_simulation_states():
    assert transport.decode_state(transport.encode_state(SAMPLE)) == SAMPLE
    measured = replace(SAMPLE, qpos=None, qvel=None)
    decoded = transport.decode_state(transport.encode_state(measured))
    assert InputStatus(transport.UNREADABLE, False) in decoded.inputs
    plain = replace(SAMPLE, sim_data=None)
    doc = json.loads(transport.encode_state(plain))
    assert "sim_data" not in doc
    assert transport.decode_state(json.dumps(doc)) == plain


@pytest.mark.parametrize("bad", [
    None, "1", [], {"qpos": [1.0]}, {"__class__": []}, {"unknown": []},
    {"ctrl": [True]}, {"xpos": [None]}, {"xquat": ["1"]}, {"sensordata": [float("inf")]},
    {"cvel": 1.0}, {"qfrc_bias": [[1.0]]},
])
def test_bad_buffers_mark_the_frame_unreadable(bad):
    doc = json.loads(transport.encode_state(SAMPLE))
    state = transport.decode_state(json.dumps({**doc, "sim_data": bad}))
    assert InputStatus(transport.UNREADABLE, False) in state.inputs


class Page(MemoryBus):
    connected = True
    connection = 1


@pytest.mark.parametrize("field", ["sensordata", "ctrl", "xquat"])
def test_web_simulation_forwards_exact_buffers_and_rejects_rewritten_heartbeat(field):
    page, bus = Page(), MemoryBus()
    sim = WebSimulation(bus, page)
    received = []
    bus.subscribe(STATE, lambda text: received.append(transport.decode_state(text)))
    page.publish(INFO, transport.encode_info(DESCRIPTION))
    page.publish(STATE, transport.encode_state(SAMPLE))
    page.spin(0.01)
    bus.spin(0.01)
    sim.check_ready()
    assert received == [SAMPLE]
    changed = replace(SAMPLE, sim_data={**SAMPLE.sim_data, field: tuple(-v for v in SAMPLE.sim_data[field])})
    page.publish(STATE, transport.encode_state(changed))
    page.spin(0.01)
    with pytest.raises(Refused, match="changed without a step"):
        sim.check_ready()


@pytest.mark.parametrize("field", ["ctrl", "actuator_force", "actuator_length", "actuator_velocity"])
def test_web_simulation_refuses_wrong_actuator_dimensions(field):
    page = Page()
    sim = WebSimulation(MemoryBus(), page)
    page.publish(INFO, transport.encode_info(DESCRIPTION))
    page.publish(STATE, transport.encode_state(replace(SAMPLE, sim_data={field: (0.5, 0.2)})))
    page.spin(0.01)
    with pytest.raises(Refused, match="actuator"):
        sim.check_ready()


@pytest.mark.parametrize("native", [False, True])
def test_policy_reads_the_gyro_sample_from_mj_step_and_original_ctrl(tmp_path, native, monkeypatch):
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    import numpy as np

    source = ARM_CONTROLLER.replace(
        "target=constant({target!r}).action()",
        'control=(robot.sensor_data("imu_ang_vel", size=3)[[0, 1]] + robot.mujoco("ctrl", 2)).action()',
    )
    folder = write_arm_project(tmp_path / "arm", controller=source)
    xml = folder / "robot.xml"
    text = xml.read_text().replace(
        '<joint name="joint0"', '<site name="imu"/><joint name="joint0"'
    ).replace(
        "</mujoco>", '<sensor><jointpos joint="joint0"/><gyro name="imu_ang_vel" site="imu"/></sensor></mujoco>'
    )
    if native:
        text = text.replace("<motor ", '<position kp="0.55" ctrlrange="-10 10" ')
    xml.write_text(text)
    with closing(CompiledProject(folder)) as project:
        project.prepare()
        project.reset()
        model, data = project.physics.model, project.physics.data
        adapter = SimAdapter(model, data)
        data.ctrl[:] = (0.35, -0.45)
        data.qvel[:] = (0.5, 0.0)
        mujoco.mj_step(model, data)
        state = transport.decode_state(transport.encode_state(adapter.snapshot()))
        assert set(state.sim_data) == set(SIM_DATA_CORE)
        for name, values in state.sim_data.items():
            assert values == tuple(getattr(data, name).flat)
        if native:
            assert state.joints[0].effort != state.sim_data["ctrl"][0]
        expected = data.sensor("imu_ang_vel").data[:2].astype(np.float32) + data.ctrl.astype(np.float32)
        data.sensordata[:] = data.ctrl[:] = 0.0

        def forbidden(*args):
            pytest.fail("the controller must not build or advance another simulation")

        with monkeypatch.context() as patch:
            for function in ("MjData", "mj_forward", "mj_step"):
                patch.setattr(mujoco, function, forbidden)
            np.testing.assert_array_equal(project.compute(state, simulation=True).control, expected)
            for name in ("ctrl", "sensordata"):
                partial = {k: v for k, v in state.sim_data.items() if k != name}
                with pytest.raises(AdapterError, match=f"missing simulation fields: sim_data.{name}"):
                    project.compute(replace(state, sim_data=partial), simulation=True)
        for name, values in state.sim_data.items():
            for bad in (values[1:], (float("inf"),) * len(values)):
                invalid = replace(state, sim_data={**state.sim_data, name: bad})
                with pytest.raises(AdapterError, match=f"finite sim_data.{name}"):
                    project.observations.validate(invalid, simulation=True)
        with pytest.raises(AdapterError, match="simulation state"):
            project.observations.validate(state, simulation=False)


def test_projected_gravity_uses_the_body_orientation_sampled_by_mj_step(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    import numpy as np

    from botlab._runtime._observations._kinematics import projected_gravity_from_quaternion

    source = ARM_CONTROLLER.replace(
        "target=constant({target!r}).action()",
        'control=robot.projected_gravity(target="arm")[[0, 2]].action()',
    )
    folder = write_arm_project(tmp_path / "arm", controller=source)
    xml = folder / "robot.xml"
    xml.write_text(xml.read_text().replace(
        '<body pos="0 0 -0.2"><joint name="joint0"', '<body pos="0 0 -0.2" name="arm"><joint name="joint0"'
    ).replace("<motor ", '<position kp="0.55" ctrlrange="-10 10" '))
    with closing(CompiledProject(folder)) as project:
        project.prepare()
        project.reset()
        model, data = project.physics.model, project.physics.data
        adapter = SimAdapter(model, data)
        data.qvel[:] = (0.5, 0.0)
        mujoco.mj_step(model, data)
        state = transport.decode_state(transport.encode_state(adapter.snapshot()))
        gravity = projected_gravity_from_quaternion(data.body("arm").xquat.astype(np.float32))
        original = project.compute(state, simulation=True)
        np.testing.assert_array_equal(original.control, gravity[[0, 2]])
        with pytest.raises(AdapterError, match="sim_data.xquat"):
            project.compute(replace(state, sim_data=None), simulation=True)


@pytest.mark.parametrize(("expression", "field", "indices"), [
    ('robot.mujoco("geom.xpos.all", 9)[[0, 2]]', "geom_xpos", [0, 2]),
    ('robot.mujoco("qfrc.bias", 2)', "qfrc_bias", [0, 1]),
    ('robot.mujoco("actuator.velocity.all", 2)', "actuator_velocity", [0, 1]),
])
def test_extra_buffers_are_only_sent_on_demand_and_never_rebuilt(tmp_path, expression, field, indices):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    import numpy as np

    source = ARM_CONTROLLER.replace("target=constant({target!r}).action()", f"control={expression}.action()")
    with closing(CompiledProject(write_arm_project(tmp_path / "arm", controller=source))) as project:
        project.prepare()
        project.reset()
        model, data = project.physics.model, project.physics.data
        adapter = SimAdapter(model, data)
        assert project.observations.sim_fields == {field}
        plain = adapter.snapshot()
        assert plain.sim_data["sensordata"] == ()
        assert field not in plain.sim_data
        with pytest.raises(AdapterError, match=f"sim_data.{field}"):
            project.compute(plain, simulation=True)
        with pytest.raises(AdapterError, match="unknown simulation fields"):
            adapter.snapshot(fields={"qpos"})

        # The producer can report values that cannot be inferred from qpos/qvel.
        getattr(data, field).flat[indices] = [0.75, -0.25]
        sample = adapter.snapshot(fields=project.observations.sim_fields)
        state = transport.decode_state(transport.encode_state(sample))
        result = project.compute(state, simulation=True)
        np.testing.assert_array_equal(result.control, [0.75, -0.25])


def test_pd_observations_using_coordinates_and_last_action_do_not_need_sim_data(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    source = ARM_CONTROLLER.replace(
        "constant({target!r}).action()", "(robot.joint_position() + robot.last_action()).action()"
    )
    with closing(CompiledProject(write_arm_project(tmp_path / "arm", controller=source))) as project:
        project.prepare()
        project.reset()
        state = SimAdapter(project.physics.model, project.physics.data).snapshot()
        for _ in range(2):
            assert project.compute(replace(state, sim_data=None), simulation=True).pd is not None


@pytest.mark.parametrize(("expression", "dependencies"), [
    ("robot.base_angular_velocity(imu_sensors=False)", set()),
    ('robot.mujoco("body.angvel.world", 3, target="root")', {"body_angvel_world"}),
])
def test_frame_conversions_use_the_reported_body_velocities(tmp_path, expression, dependencies):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    source = ARM_CONTROLLER.replace("target=constant({target!r}).action()", f"control={expression}[[0, 1]].action()")
    with closing(CompiledProject(write_arm_project(tmp_path / "arm", controller=source))) as project:
        project.prepare()
        project.reset()
        model, data = project.physics.model, project.physics.data
        data.body("root").cvel[:2] = [0.25, -0.75]
        state = SimAdapter(model, data).snapshot(fields=project.observations.sim_fields)
        assert state.sim_data.keys() - SIM_DATA_CORE.keys() == dependencies
        assert list(project.compute(state, simulation=True).control) == [0.25, -0.75]
        required = next(iter(dependencies), "cvel")
        partial = {k: v for k, v in state.sim_data.items() if k != required}
        with pytest.raises(AdapterError, match=f"sim_data.{required}"):
            project.compute(replace(state, sim_data=partial), simulation=True)
