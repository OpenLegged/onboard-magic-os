"""A policy reuses the static model binding, never a previous target."""

from dataclasses import replace
from shutil import copytree
from unittest.mock import Mock

import pytest
import yaml

from omo import contract, replay
from omo._errors import AdapterError
from omo.adapter import load_manifest
from omo.contract import MODES, Gate, JointLimits, Range
from omo.sim import SimAdapter
from tests.omo.conftest import EXAMPLE, control, pd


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
        targets = dict(layout.targets(None, columns))
        assert targets["joint0"].q_des == pytest.approx(0.123)
        assert targets["joint0"].kp == 7
        resolve.assert_not_called()
        for key in ("ctrl_indices", "qpos_indices", "qvel_indices"):
            columns[key][:] = columns[key][::-1]
        assert layout.targets(None, columns)[0] == ("joint1", targets["joint0"])
        resolve.assert_called_once()
        columns["qpos_indices"][0] = 0
        with pytest.raises(AdapterError, match="wrong model indices"):
            layout.targets(None, columns)
        columns["qpos_indices"][0] = 1
        columns["ctrl_indices"][1] = 1
        with pytest.raises(AdapterError, match="duplicate PD actuator"):
            layout.targets(None, columns)
