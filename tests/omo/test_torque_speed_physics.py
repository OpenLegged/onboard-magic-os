"""Torque-speed envelopes and ``jointNames`` at the local BotLab/MuJoCo boundary.

The physics adapter is botlab-python's ``MujocoPhysics``; OMO attaches its
limiter through ``set_substep_limiter`` and checks ``jointNames`` before it
(``omo.sim.limits.install``). ``CompiledProject`` does both for a project;
these tests drive the adapter directly to pin what the attachment does,
including which actuator and which velocity slot each curve is bound to when
the model holds more than the robot.
"""

import mujoco
import pytest
import yaml
from botlab._runtime._compose import compose_entry_xml, load_extra_robot_text
from botlab._runtime._physics import MujocoPhysics

from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.host import ControlHost
from omo.sim import limits
from tests.omo.conftest import ARM_CONFIG, ARM_CONTROLLER, arm_xml, profile_path, write_arm_project

HINGE_XML = """
<mujoco>
  <worldbody>
    <body name="arm" pos="0 0 0.5">
      <joint name="hinge" type="hinge" axis="0 1 0" damping="0.1"/>
      <geom name="arm_geom" type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="hinge_motor" joint="hinge" gear="1"/>
  </actuator>
</mujoco>
"""

DUCK_XML = """
<mujoco>
  <worldbody>
    <body name="duck" pos="0 0 0.3">
      <freejoint name="root"/>
      <geom name="body_geom" type="sphere" size="0.05" mass="0.5"/>
      <body name="leg" pos="0 0 -0.1">
        <joint name="knee" type="hinge" axis="0 1 0"/>
        <geom name="leg_geom" type="capsule" fromto="0 0 0 0 0 -0.15" size="0.015" mass="0.1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="knee_motor" joint="knee" gear="1"/>
  </actuator>
</mujoco>
"""

ROBOT_CONFIG = {
    "actionDimension": 1,
    "jointQposOffset": 7,
    "jointQvelOffset": 6,
}

#: A free-joint ball ahead of a hinge robot in qpos / qvel: the hinge is the
#: model's first actuator but its seventh velocity slot.
BALL_AND_HINGE_XML = """
<mujoco>
  <worldbody>
    <body name="ball" pos="1 0 0.1">
      <freejoint name="ball_root"/>
      <geom name="ball_geom" type="sphere" size="0.1" mass="0.35"/>
    </body>
    <body name="arm" pos="0 0 0.5">
      <joint name="hinge" type="hinge" axis="0 1 0" damping="0.1"/>
      <geom name="arm_geom" type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="hinge_motor" joint="hinge" gear="1"/>
  </actuator>
</mujoco>
"""


def make_pd(target, kps, kds, effort_min, effort_max, **indices):
    pd = {
        "target": target, "kps": kps, "kds": kds,
        "effort_min": effort_min, "effort_max": effort_max,
    }
    pd.update(indices)
    return pd


def _preset(**efforts):
    curves = {
        name: {"max_effort": value, "rated_speed": 2, "no_load_speed": 6}
        for name, value in efforts.items()
    }
    return {"jointNames": list(efforts), "torqueSpeed": curves}


def _robot(name="robot", **efforts):
    return {"kind": "robot", "id": name, "config": _preset(**efforts)}


def _open(xml, resources, project=None):
    """botlab-python's adapter for ``xml`` with OMO's checks and limiter attached."""
    physics = MujocoPhysics.from_xml_string(xml, mujoco, resources=resources)
    return physics, limits.install(physics, project, resources)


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
    opened = CompiledProject(project)
    try:
        assert opened.torque_speed["joint0"].max_effort == 0.12
        path.write_text(yaml.safe_dump({**config, **_preset(joint0=5, joint1=7)}))
        opened.session.step_native(0)
        assert opened.physics.actuator_force() == pytest.approx([0.12, -0.11])
    finally:
        opened.close()


def test_botlab_pythons_own_adapter_does_not_limit(tmp_path):
    """``botlab run`` is botlab-python's CLI: it opens the project without OMO's
    attachment, so the same preset leaves the torque unclipped there."""
    from botlab import open_headless

    controller = ARM_CONTROLLER.replace("config={config!r}", 'preset="arm.preset.yaml"')
    project = write_arm_project(tmp_path / "arm", controller=controller, target=(0.9, -1.4))
    (project / "arm.preset.yaml").write_text(yaml.safe_dump(
        {"kind": "robot", **ARM_CONFIG, **_preset(joint0=0.12, joint1=0.11)}))
    with open_headless(project) as run:
        assert not hasattr(run.physics, "torque_speed")
        run.step()
        assert run.physics.actuator_force() != pytest.approx([0.12, -0.11])


def test_mixed_inputs_recheck_velocity_and_recover_torque_every_substep():
    xml = arm_xml(floating=True, order=(1, 0), ctrlrange=' ctrlrange="-8 9"')
    physics, (curves, _check) = _open(xml, [_robot(joint0=12, joint1=10)])
    assert list(curves) == ["joint0", "joint1"]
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
    physics, _ = _open(HINGE_XML, [_robot(hinge=12)])
    physics.data.qvel[0] = 6
    with pytest.raises(RuntimeError, match="substep limiter failed.*empty") as caught:
        physics.step_substeps(1, substep_pd=make_pd([1], [10], [0], [1], [10]))
    assert isinstance(caught.value.__cause__, AdapterError)
    assert physics.data.time == 0


@pytest.mark.parametrize("has_profile", [False, True])
def test_no_curves_preserves_non_unit_gear(tmp_path, has_profile):
    if has_profile:
        profile_path(tmp_path).write_text("conditioning: {torque_speed: {}}\n", encoding="utf-8")
    xml = HINGE_XML.replace('gear="1"', 'gear="2"')
    resource = {"id": "robot", "kind": "robot", "config": {}}
    physics, (curves, _check) = _open(xml, [resource], tmp_path)
    assert curves is None
    physics.step_substeps(1, ctrl=[3.0])
    assert physics.data.ctrl[0] == 3


def test_configured_curves_require_exact_native_names_and_direct_torque_motors():
    with pytest.raises(AdapterError, match="simulated joints"):
        _open(HINGE_XML, [_robot(other=12)])
    with pytest.raises(AdapterError, match="native joint order"):
        _open(arm_xml(), [_robot(joint1=7, joint0=5)])
    xml = HINGE_XML.replace('gear="1"', 'gear="2"')
    with pytest.raises(AdapterError, match="direct joint torque"):
        _open(xml, [_robot(hinge=12)])


def test_declared_joint_names_bind_to_sensor_slots_even_without_motor_curves():
    config = {**ARM_CONFIG, "jointNames": ["joint0", "joint1"]}
    resources = [{"kind": "robot", "id": "arm", "config": config}]
    xml = arm_xml(order=(1, 0)).replace("<motor ", '<motor gear="2" ')
    assert _open(xml, resources)[0] is not None
    config["jointNames"].reverse()
    with pytest.raises(AdapterError, match="native joint order"):
        _open(xml, resources)


def test_namespaces_are_resolved_before_binding_local_preset_curves():
    """Two robots in one model: each preset's curves bind to its own robot's
    actuator and velocity slot, by the robot's scene namespace."""
    xml = compose_entry_xml(DUCK_XML, [load_extra_robot_text(DUCK_XML, "r1_")])
    resources = [_robot("first", knee=2), _robot("second", knee=4)]
    for robot in resources:
        robot["config"].update(ROBOT_CONFIG)
    physics, (curves, _check) = _open(xml, resources)
    assert list(curves) == ["knee", "r1_knee"]
    physics.step_substeps(1, ctrl=[10, -10])
    assert physics.data.ctrl == pytest.approx([2, -4])


def test_the_curves_read_the_velocity_of_their_own_joint_in_a_larger_model():
    """The limiter addresses the whole model's ``qvel`` and ``ctrl``. With a
    free ball ahead of the robot the hinge is actuator 0 but velocity slot 6:
    a curve that read the slot of its actuator index would take the ball's
    motion for the hinge's and derate the wrong joint."""
    robot = _robot(hinge=12)
    robot["config"].update(actionDimension=1, jointQposOffset=7, jointQvelOffset=6)
    physics, (curves, _check) = _open(BALL_AND_HINGE_XML, [robot])
    layout = physics.robot_layout("robot")
    assert (layout["qvel_offset"], layout["actuator_start"]) == (6, 0)
    hinge = mujoco.mj_name2id(physics.model, mujoco.mjtObj.mjOBJ_JOINT, "hinge")
    assert int(physics.model.jnt_dofadr[hinge]) == 6 and physics.model.nv == 7
    assert list(curves) == ["hinge"]
    data = physics.data
    # The hinge rotates fast (derating), the ball's free joint is still.
    data.qvel[0:6] = 0.0
    data.qvel[6] = 4             # past rated_speed 2: motoring torque is derated
    physics.step_substeps(1, ctrl=[10])
    assert float(data.ctrl[0]) == pytest.approx(6)    # 12 * (6 - 4) / (6 - 2)
    physics.reset()
    data.qvel[0:6] = 8.0         # only the ball moves fast
    data.qvel[6] = 0.0
    physics.step_substeps(1, ctrl=[10])
    assert float(data.ctrl[0]) == pytest.approx(10)   # the hinge is at rest: no derating
    physics.reset()
    data.qvel[0:6] = 0.0
    data.qvel[6] = -4.0
    # Moving the negative way: a negative request drives it on (derated to
    # -6), a positive one brakes it (the full torque).
    physics.step_substeps(1, ctrl=[-12])
    assert float(data.ctrl[0]) == pytest.approx(-6)
    physics.reset()
    data.qvel[6] = -4.0
    physics.step_substeps(1, ctrl=[12])
    assert float(data.ctrl[0]) == pytest.approx(12)
