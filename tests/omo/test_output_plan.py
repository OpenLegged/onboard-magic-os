"""A policy reuses the static model binding, never a previous target."""

from dataclasses import replace
from shutil import copytree
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from omo import contract, replay
from omo._errors import AdapterError
from omo.adapter import load_manifest
from omo.contract import MODES, Gate, JointLimits, Range
from omo.sim import SimAdapter
from tests.omo.conftest import EXAMPLE, control, pd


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
    from tests.omo.test_torque_speed_physics import HINGE_XML, make_pd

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
    from tests.omo.test_torque_speed_physics import BALL_AND_HINGE_XML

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
