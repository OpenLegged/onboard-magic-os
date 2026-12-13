"""Torque-speed envelopes at the native BotLab/MuJoCo boundary."""

import mujoco
import pytest
import yaml

from botlab import open_headless
from botlab._runtime import _compose
from botlab._runtime._physics import MujocoPhysics
from omo._errors import AdapterError
from omo.host import ControlHost
from tests.omo.conftest import ARM_CONFIG, ARM_CONTROLLER, arm_xml, profile_path, write_arm_project
from tests.runtime.test_physics import HINGE_XML, make_pd
from tests.runtime.test_physics_multirobot import DUCK_XML, ROBOT_CONFIG


def _preset(**efforts):
    curves = {
        name: {"max_effort": value, "rated_speed": 2, "no_load_speed": 6}
        for name, value in efforts.items()
    }
    return {"jointNames": list(efforts), "torqueSpeed": curves}


def _robot(name="robot", **efforts):
    return {"kind": "robot", "id": name, "config": _preset(**efforts)}


@pytest.mark.parametrize("broken_profile", [True, False])
def test_native_and_omo_use_the_declared_preset_without_a_device_profile(tmp_path, broken_profile):
    controller = ARM_CONTROLLER.replace("config={config!r}", 'preset="arm.preset.yaml"')
    project = write_arm_project(tmp_path / "arm", controller=controller)
    path = project / "arm.preset.yaml"
    config = {"kind": "robot", **ARM_CONFIG, **_preset(joint0=0.12, joint1=0.11)}
    path.write_text(yaml.safe_dump(config))
    if broken_profile:
        profile_path(project).write_text("invalid: [")
    (project / "unused.preset.yaml").write_text("kind: robot\ntorqueSpeed: {}")
    with ControlHost(project) as host:
        host.start()
        assert host.tick().receipt.accepted
        assert host.adapter.data.ctrl == pytest.approx([0.12, -0.11])
    with open_headless(project) as run:
        assert run.physics.torque_speed["joint0"].max_effort == 0.12
        path.write_text(yaml.safe_dump({**config, **_preset(joint0=5, joint1=7)}))
        run.step()
        assert run.physics.actuator_force() == pytest.approx([0.12, -0.11])


def test_mixed_inputs_recheck_velocity_and_recover_torque_every_substep():
    xml = arm_xml(floating=True, order=(1, 0), ctrlrange=' ctrlrange="-8 9"')
    physics = MujocoPhysics.from_xml_string(xml, mujoco, resources=[_robot(joint0=12, joint1=10)])
    # ctrl[0] drives joint1 via PD, ctrl[1] holds a negative raw effort for
    # joint0. Neither velocity has the same index as its actuator.
    pd = make_pd([2], [10], [0], [-7], [7], qpos_indices=[8],
                 qvel_indices=[7], ctrl_indices=[0])
    data = physics.data
    data.qvel[6:] = [-6, 6]
    velocities = iter([(-4, 4), (-1, 1), (8, -8)])
    applied = []

    def after_step(frame):
        applied.append(data.actuator_force.tolist())
        data.qvel[6:] = next(velocities, (0, 0))

    physics.step_substeps(4, ctrl=[0, -20], substep_pd=pd, observer=after_step)
    # At no load, halfway through derating, low speed, then braking. The PD
    # upper bound is +7, the raw effort's static model bound is -8.
    assert applied == [[0, 0], [5, -6], [7, -8], [7, -8]]


def test_disjoint_pd_and_speed_limits_fail_before_stepping():
    physics = MujocoPhysics.from_xml_string(HINGE_XML, mujoco, resources=[_robot(hinge=12)])
    physics.data.qvel[0] = 6
    with pytest.raises(AdapterError, match="empty"):
        physics.step_substeps(1, substep_pd=make_pd([1], [10], [0], [1], [10]))
    assert physics.data.time == 0


@pytest.mark.parametrize("has_profile", [False, True])
def test_no_curves_preserves_non_unit_gear(tmp_path, has_profile):
    if has_profile:
        profile_path(tmp_path).write_text("conditioning: {torque_speed: {}}\n", encoding="utf-8")
    xml = HINGE_XML.replace('gear="1"', 'gear="2"')
    resource = {"id": "robot", "kind": "robot", "config": {}}
    physics = MujocoPhysics.from_xml_string(xml, mujoco, project_directory=tmp_path, resources=[resource])
    assert physics.torque_speed is None
    physics.step_substeps(1, ctrl=[3.0])
    assert physics.data.ctrl[0] == 3


def test_configured_curves_require_exact_native_names_and_direct_torque_motors():
    with pytest.raises(AdapterError, match="simulated joints"):
        MujocoPhysics.from_xml_string(HINGE_XML, mujoco, resources=[_robot(other=12)])
    with pytest.raises(AdapterError, match="native joint order"):
        MujocoPhysics.from_xml_string(arm_xml(), mujoco, resources=[_robot(joint1=7, joint0=5)])
    xml = HINGE_XML.replace('gear="1"', 'gear="2"')
    with pytest.raises(AdapterError, match="direct joint torque"):
        MujocoPhysics.from_xml_string(xml, mujoco, resources=[_robot(hinge=12)])


def test_declared_joint_names_bind_to_sensor_slots_even_without_motor_curves():
    config = {**ARM_CONFIG, "jointNames": ["joint0", "joint1"]}
    resources = [{"kind": "robot", "id": "arm", "config": config}]
    xml = arm_xml(order=(1, 0)).replace("<motor ", '<motor gear="2" ')
    assert MujocoPhysics.from_xml_string(xml, mujoco, resources=resources).torque_speed is None
    config["jointNames"].reverse()
    with pytest.raises(AdapterError, match="native joint order"):
        MujocoPhysics.from_xml_string(xml, mujoco, resources=resources)


def test_namespaces_are_resolved_before_binding_local_preset_curves():
    xml = _compose.compose_entry_xml(DUCK_XML, [_compose.load_extra_robot_text(DUCK_XML, "r1_")])
    resources = [_robot("first", knee=2), _robot("second", knee=4)]
    for robot in resources:
        robot["config"].update(ROBOT_CONFIG)
    physics = MujocoPhysics.from_xml_string(xml, mujoco, resources=resources)
    assert list(physics.torque_speed) == ["knee", "r1_knee"]
    physics.step_substeps(1, ctrl=[10, -10])
    assert physics.data.ctrl == pytest.approx([2, -4])
