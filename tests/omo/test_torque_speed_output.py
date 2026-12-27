"""Torque-speed envelopes, declared joint names and output planning at the BotLab/MuJoCo boundary."""

from __future__ import annotations

from dataclasses import replace
from shutil import copytree
from unittest.mock import Mock

import mujoco
import numpy as np
import pytest
import yaml
from botlab._runtime._compose import compose_entry_xml, load_extra_robot_text
from botlab._runtime._physics import MujocoPhysics

from omo import contract, replay
from omo._errors import AdapterError
from omo.adapter import load_manifest
from omo.botlab_project import CompiledProject
from omo.contract import MODES, Gate, JointLimits, Range
from omo.host import ControlHost
from omo.sim import SimAdapter, limits
from tests.omo.conftest import (
    ARM_CONFIG,
    ARM_CONTROLLER,
    EXAMPLE,
    arm_xml,
    control,
    pd,
    profile_path,
    write_arm_project,
)

# -- torque-speed physics ---------------------------------------------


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

# -- output plan ------------------------------------------------------


def _arm_at_limits(tmp_path, targets, *, enabled=True):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    path = copytree(EXAMPLE, tmp_path / "arm")
    controller = path / "controller.py"
    controller.write_text(controller.read_text().replace("[0.9, -1.4]", str(targets)))
    preset_file = path / "arm.preset.yaml"
    preset = yaml.safe_load(preset_file.read_text())
    limits = {"joint0": [-0.97, 1], "joint1": [-1, 0.92]}
    preset["limits"]["position"] = limits
    preset["limitPdTargetToJointRange"] = enabled
    preset_file.write_text(yaml.safe_dump(preset))
    return replay.ReplayController(path, manifest=load_manifest(path))


@pytest.mark.parametrize("enabled", [True, False])
def test_graph_recovers_only_active_float32_position_endpoints(tmp_path, enabled):
    endpoints = [-0.97, 0.92]
    rounded = [float(np.float32(x)) for x in endpoints]
    assert rounded[0] < endpoints[0] and rounded[1] > endpoints[1]
    with _arm_at_limits(tmp_path, endpoints, enabled=enabled) as policy:
        physics = policy.project.physics
        state = SimAdapter(physics.model, physics.data).state()
        frame = policy.compute(state)
        assert list(policy.project.last_result.substep_pd["target"]) == rounded
        expected = endpoints if enabled else rounded
        assert [target.q_des for _, target in frame.targets] == expected
        assert policy.project.output.clipped_joints == (["joint0", "joint1"] if enabled else [])


def test_local_model_clips_finite_targets_and_resets_report_each_frame():
    import mujoco

    from omo.output import OutputLayout
    model = mujoco.MjModel.from_xml_string(HINGE_XML)
    model.jnt_limited[0] = True
    model.jnt_range[0] = [-0.97, 0.7]
    rounded = float(np.float32(-0.97))
    columns = make_pd([rounded], [10.0], [1.0], [-1.0], [1.0],
                      ctrl_indices=[0], qpos_indices=[0], qvel_indices=[0])
    layout = OutputLayout(model, (None, columns))
    assert layout.clipped_joints == []
    assert layout.targets(None, columns)[0][1].q_des == -0.97
    assert layout.clipped_joints == ["hinge"]
    unbounded = OutputLayout(model, (None, columns), limit_pd_target_to_joint_range=False)
    assert unbounded.targets(None, columns)[0][1].q_des == rounded
    for value, expected in ((np.nextafter(-0.97, -np.inf), -0.97), (17., 0.7)):
        columns["target"][0] = value
        assert layout.targets(None, columns)[0][1].q_des == expected
        assert layout.clipped_joints == ["hinge"]
    for value in (-0.97, np.float32(0.7), -np.inf, np.inf, np.nan):
        columns["target"][0] = value
        result = layout.targets(None, columns)[0][1].q_des
        assert result == value or (np.isnan(result) and np.isnan(value))
        assert layout.clipped_joints == []

    # An empty intersection has no valid endpoint. The gate must still reject it.
    disjoint = {"hinge": JointLimits(position=Range(2, 1))}
    layout.bind_pd_limits(disjoint)
    columns["target"][0] = 1.5
    targets = layout.targets(None, columns)
    assert targets[0][1].q_des == 1.5 and not layout.clipped_joints
    assert "q_des" in contract.check_frame(control(targets=targets), Gate("sim", 1, MODES, disjoint), now=0)


def test_raw_frame_with_float32_rounding_still_fails_the_gate():
    gate = Gate("sim", 1, MODES, {"joint0": JointLimits(position=Range(-0.97, 1))})
    frame = control(targets=(("joint0", pd(q_des=float(np.float32(-0.97)))),))
    assert "q_des" in contract.check_frame(frame, gate, now=0)


@pytest.mark.parametrize(("index", "direction"), [(0, -np.inf), (1, np.inf)])
def test_graph_rejects_past_float32_endpoint_and_requires_a_device_reset(tmp_path, index, direction):
    expected = [0.25, -0.125]
    expected[index] = [-0.97, 0.92][index]
    targets = expected.copy()
    targets[index] = float(np.nextafter(np.float32(expected[index]), np.float32(direction)))
    with _arm_at_limits(tmp_path, targets) as policy:
        physics = policy.project.physics
        state = SimAdapter(physics.model, physics.data).state()
        with pytest.raises(AdapterError, match=rf"joint{index}.*q_des.*outside"):
            policy.compute(state)
        assert list(policy.project.last_result.substep_pd["target"]) == targets
        assert policy.project.output.clipped_joints == []
        with pytest.raises(AdapterError, match="reset required"):
            policy.compute(replace(state, sequence=1, stamp=.02))


def test_policy_checks_each_new_command_once_and_rebinds_after_reset(tmp_path, monkeypatch):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    path = copytree(EXAMPLE, tmp_path / "arm")
    preset_file = path / "arm.preset.yaml"
    preset = yaml.safe_load(preset_file.read_text())
    preset["limitPdTargetToJointRange"] = False
    preset_file.write_text(yaml.safe_dump(preset))
    with replay.ReplayController(path, manifest=load_manifest(path)) as policy:
        physics = policy.project.physics
        state = SimAdapter(physics.model, physics.data).state()
        shape = Mock(wraps=contract._malformed)
        bounds = Mock(wraps=contract._check_targets)
        monkeypatch.setattr(contract, "_malformed", shape)
        monkeypatch.setattr(contract, "_check_targets", bounds)
        first = policy.compute(state)
        second = policy.compute(replace(state, sequence=1, stamp=0.02))
        assert shape.call_count == bounds.call_count == 2
        gate1, gate2 = (call.args[1] for call in bounds.call_args_list)
        assert gate1.joints is gate2.joints
        assert gate1.joints["joint0"].position is None
        assert gate2.session == first.session == second.session
        assert gate2.last_sequence == first.sequence
        policy.reset()
        third = policy.compute(replace(state, generation=2))
        assert third.session != second.session and third.sequence == 1
        gate3 = bounds.call_args.args[1]
        assert gate3.generation == 2 and gate3.last_sequence == -1


@pytest.mark.parametrize(("value", "error"), [
    (-1.1, r"q_des -1.1 is outside \[-1, 2\]"),
    (0.0, None),
    (1.0, None),
    (1.2, r"q_des 1.2 is outside \[0, 1\]"),
    (float("nan"), "q_des must be a finite number"),
])
def test_combined_bounds_report_the_violated_source_range(value, error):
    first = Gate("sim", 1, MODES, {"joint0": JointLimits(position=Range(-1, 2))})
    second = replace(first, joints={"joint0": JointLimits(position=Range(0, 1))})
    gate = replay._combined_gate(first, second)
    frame = control(targets=(("joint0", pd(q_des=value)),))
    if error:
        with pytest.raises(AdapterError, match=error):
            replay._check(frame, gate, 0, sources=(first, second))
    else:
        replay._check(frame, gate, 0, sources=(first, second))


def test_output_layout_matches_pd_indices_against_full_model_coordinates():
    """With a free ball ahead of the robot, the plan's absolute PD coordinates
    (qpos 7, qvel 6) are accepted; robot-local/truncated indices are refused."""
    import mujoco

    from omo.output import OutputLayout
    model = mujoco.MjModel.from_xml_string(BALL_AND_HINGE_XML)
    payload = (None, {
        "target": [0.0], "kps": [10.0], "kds": [1.0],
        "effort_min": [-1.0], "effort_max": [1.0],
        "qpos_indices": [7], "qvel_indices": [6], "ctrl_indices": [0],
    })
    layout = OutputLayout(model, payload)
    assert list(layout.targets(*payload))
    for key in ("qpos_indices", "qvel_indices"):
        wrong = {**payload[1], key: [0]}
        with pytest.raises(AdapterError, match="wrong model indices"):
            layout.targets(None, wrong)


def test_cached_actuator_plan_reuses_indices_but_reads_current_columns(monkeypatch):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    with replay.ReplayController(EXAMPLE) as policy:
        layout = policy.project.output
        physics = policy.project.physics
        policy.compute(SimAdapter(physics.model, physics.data).state())
        columns = {name: values.copy() for name, values in policy.project.last_result.substep_pd.items()}
        resolve = Mock(wraps=layout._resolve_pd)
        monkeypatch.setattr(layout, "_resolve_pd", resolve)
        columns["target"][0] = 0.123
        columns["kps"][0] = 7
        with pytest.raises(AdapterError, match="one tau_ff"):
            layout.targets(None, dict(columns, tau_ff=[1.]))
        columns["tau_ff"] = [.25, -.75]
        targets = dict(layout.targets(None, columns))
        assert targets["joint0"].tau_ff == .25
        assert targets["joint1"].tau_ff == -.75
        assert targets["joint0"].q_des == pytest.approx(0.123)
        assert targets["joint0"].kp == 7
        resolve.assert_not_called()
        for key in ("ctrl_indices", "qpos_indices", "qvel_indices"):
            columns[key][:] = columns[key][::-1]
        # The second row now drives joint0. Its former joint's ±7 budget
        # cannot follow it to a motor that only permits ±5.
        with pytest.raises(AdapterError, match="joint0.*effort range"):
            layout.targets(None, columns)
        columns["effort_min"][1], columns["effort_max"][1] = -5, 5
        assert layout.targets(None, columns)[0] == ("joint1", targets["joint0"])
        resolve.assert_called_once()
        layout.bind_pd_limits({"joint1": JointLimits(position=Range(-1, 0))})
        reordered = dict(layout.targets(None, columns))
        assert reordered["joint1"] == replace(targets["joint0"], q_des=0.)
        assert reordered["joint0"] == replace(targets["joint1"], tau_min=-5., tau_max=5.)
        assert layout.clipped_joints == ["joint1"]
        columns["qpos_indices"][0] = 0
        with pytest.raises(AdapterError, match="wrong model indices"):
            layout.targets(None, columns)
        columns["qpos_indices"][0] = 1
        columns["ctrl_indices"][1] = 1
        with pytest.raises(AdapterError, match="duplicate PD actuator"):
            layout.targets(None, columns)
