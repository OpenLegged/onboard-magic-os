"""The standalone CLI and OMO's measured-state replay consume the same SDK project."""

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from botlab._project import STANDARD_PYTHON_MAIN, evict_project_modules, load_project
from botlab._release import _compiled_plan
from omo._errors import AdapterError
from omo.adapter.manifest import load_manifest
from omo.contract import IDLE, POSITION_PD, ImuSample, InputStatus, JointSample, RobotState, torque
from omo.replay import ReplayController

ROOT = Path(__file__).resolve().parents[2]
BINARY = os.environ.get("OMO_RUNTIME_BIN")
pytestmark = pytest.mark.skipif(not BINARY, reason="set OMO_RUNTIME_BIN to the built omo-runtime")
requires_onnx = pytest.mark.skipif(os.environ.get("OMO_RUNTIME_ONNX") != "1", reason="requires ONNX Runtime")


def project(tmp_path, name="arm"):
    path = shutil.copytree(ROOT / "examples" / name, tmp_path / name, ignore=shutil.ignore_patterns("__pycache__"))
    # The example entry points differ only in import order from the release compiler's template.
    (path / "main.py").write_text(STANDARD_PYTHON_MAIN, encoding="utf-8")
    return path


def compile_plan(path):
    original_path = sys.path[:]
    try:
        compiled = _compiled_plan(load_project(path))
        assert compiled is not None
        plan = path / "control-plan.json"
        plan.write_bytes(compiled[1])
        return plan
    finally:
        sys.path[:] = original_path
        evict_project_modules(path)


def run_cli(command, plan, samples=()):
    # Run outside the project to exercise plan-relative asset resolution.
    return subprocess.run(
        [str(Path(BINARY).resolve()), command, str(plan)], cwd=plan.parent.parent,
        input="".join(json.dumps(row, allow_nan=False) + "\n" for row in samples),
        capture_output=True, text=True, timeout=20, check=False,
    )


def reference(path, samples):
    """Evaluate measurements, never stepping physics or reimplementing the graph."""
    outputs = []
    # arm.xml has no joint ranges. The device profile inherits jointPositionLimits
    # from the preset and enforces them when limitPdTargetToJointRange is enabled.
    profile = path / "config" / "sim2real.yaml"
    manifest = load_manifest(profile) if profile.is_file() else None
    with ReplayController(path, manifest=manifest) as replay:
        axes = replay.project.output.actuation
        names = sorted(axes, key=lambda name: axes[name].qpos)
        for tick, row in enumerate(samples):
            if row.get("reset"):
                replay.reset()
                continue
            joints = tuple(
                JointSample(name, q, dq, 0.0)
                for name, q, dq in zip(names, row["position"], row["velocity"], strict=True)
            )
            inputs = (InputStatus("joint_state", True),)
            imu = None
            if "orientation" in row:
                imu = ImuSample(tuple(row["orientation"]), tuple(row["angular_velocity"]), (0, 0, 9.81))
                inputs += (InputStatus("imu", True),)
            frame = replay.compute(RobotState("replay", 0, tick, tick / replay.control_hz, IDLE, joints, inputs, imu))
            assert frame.mode == POSITION_PD
            by_name = dict(frame.targets)
            targets = [by_name[name] for name in names]
            assert all(t.tau_min == -t.tau_max for t in targets)
            outputs.append({
                "position": [t.q_des for t in targets],
                "velocity": [t.dq_des for t in targets],
                "kp": [t.kp for t in targets],
                "kd": [t.kd for t in targets],
                "feedforward": [t.tau_ff for t in targets],
                "effort_limit": [t.tau_max for t in targets],
                "effort": [
                    torque(frame.mode, target, joint.position, joint.velocity)
                    for target, joint in zip(targets, joints, strict=True)
                ],
            })
    return outputs


def compare(path, samples):
    expected = reference(path, samples)
    plan = compile_plan(path)
    check = run_cli("check", plan)
    assert check.returncode == 0, check.stderr
    replay = run_cli("replay", plan, samples)
    assert replay.returncode == 0, replay.stderr
    actual = [json.loads(line) for line in replay.stdout.splitlines()]
    assert len(actual) == len(expected)
    for tick, (result, oracle) in enumerate(zip(actual, expected, strict=True)):
        assert result.keys() == oracle.keys()
        for field, vector in oracle.items():
            assert result[field] == pytest.approx(vector, abs=1e-6, rel=1e-6), (tick, field)
    return actual


def feedback(name):
    return [json.loads(line) for line in (ROOT / "runtime" / "examples" / f"{name}.jsonl").read_text().splitlines()]


def test_arm_targets_and_effort_saturation(tmp_path):
    actual = compare(project(tmp_path), feedback("arm"))
    assert actual[0]["effort"] == [5, -7]
    assert actual[-1]["effort"] == [-5, 7]


def arm_expression(tmp_path, expression, **overrides):
    path = project(tmp_path)
    preset = path / "arm.preset.yaml"
    config = yaml.safe_load(preset.read_text())
    config.update(overrides)
    preset.write_text(yaml.safe_dump(config))
    (path / "controller.py").write_text(f'''from botlab import PolicyController, Robot, concat, constant, history, project
project("Arm", control_hz=50, physics_hz=200)
robot = Robot("assets/robot.xml", preset="arm.preset.yaml")

def create_controller(sim):
    return PolicyController(robot, target=({expression}).action())
''')
    return path


def test_affine_velocity_and_signal_clamp(tmp_path):
    path = arm_expression(tmp_path, "(robot.joint_velocity() * 2.0 - 0.25).clip(-0.875, 0.625)")
    actual = compare(path, feedback("arm"))
    assert actual[1]["position"] == pytest.approx([0.15, -0.85])
    assert actual[2]["position"] == [-0.875, 0.625]


def test_history_by_term_and_single_element_fill(tmp_path):
    path = arm_expression(tmp_path, """history(
        concat([robot.joint_position(), robot.joint_velocity()]), 2, layout="by-term", fill=[0.25],
    )[[2, 5]]""")
    rows = feedback("arm")
    actual = compare(path, rows)
    assert actual[0]["position"] == [0.25, 0.25]
    assert actual[1]["position"] == [0.875, 0.25]
    assert actual[2]["position"] == pytest.approx([1.75, -0.3])


def test_strided_history_of_reordered_and_scaled_joints(tmp_path):
    path = arm_expression(tmp_path, """history(
        robot.joint_position(default=[0.125, -0.25], scale=[2, -1], order=[1, 0]),
        3, stride=2, layout="by-frame", order="newest-first", fill=[0.75, -1.125],
    )[[0, 5]]""")
    # Gather the newest frame's first joint and the second joint four ticks ago.
    rows = [{"position": [t / 8, -t / 8], "velocity": [0, 0]} for t in range(9)]
    actual = compare(path, [*rows, {"reset": True}, *rows[:2]])
    assert actual[0]["position"] == [0.75, -1.125]
    assert actual[1]["position"] == [-0.125, -1.125]
    assert actual[5]["position"] == [0.375, 0]
    assert actual[8]["position"] == [0.75, 0.75]
    assert actual[-2:] == actual[:2]


@pytest.mark.parametrize("enforce", [True, False])
def test_pd_position_limits_reject_instead_of_clamping(tmp_path, enforce):
    path = arm_expression(tmp_path, "constant([2.25, -2.4])", limitPdTargetToJointRange=enforce)
    sample = feedback("arm")[:1]
    if enforce:
        with pytest.raises(AdapterError, match="q_des .* outside"):
            reference(path, sample)
        result = run_cli("replay", compile_plan(path), sample)
        assert result.returncode > 0 and result.stderr
        assert not result.stdout.strip()
    else:
        actual = compare(path, sample)
        assert actual[0]["position"] == pytest.approx([2.25, -2.4])
        assert actual[0]["effort"] == [5, -7]


@requires_onnx
def test_floating_arm_negate_onnx_and_projected_gravity(tmp_path):
    actual = compare(project(tmp_path, "floating-arm"), feedback("floating-arm"))
    assert actual[0]["position"] == pytest.approx([0.075, -1.3])
    assert actual[2]["position"] == pytest.approx([-0.3, 0.7])


def memory_project(tmp_path):
    path = project(tmp_path)
    preset = path / "arm.preset.yaml"
    config = yaml.safe_load(preset.read_text())
    config.update(policyJointOrder=[1, 0], motorJointOrder=[1, 0])
    preset.write_text(yaml.safe_dump(config))
    (path / "controller.py").write_text('''from botlab import PolicyController, Robot, concat, history, project
project("Memory", control_hz=50, physics_hz=200)
robot = Robot("assets/robot.xml", preset="arm.preset.yaml")

def create_controller(sim):
    oldest = history(robot.joint_position(), 2).at(0)
    action = concat([oldest, robot.last_action().at(0)]).action()
    return PolicyController(robot, target=action[robot.motor_order])
''')
    return path


def test_policy_order_history_previous_action_and_reset(tmp_path):
    rows = [
        {"position": [0.125, 0.375], "velocity": [0, 0]},
        {"position": [-0.25, -0.625], "velocity": [0.125, -0.25]},
        {"position": [0.5, 0.125], "velocity": [-0.125, 0.25]},
    ]
    actual = compare(memory_project(tmp_path), [*rows, {"reset": True}, *rows])
    assert [row["position"] for row in actual[:3]] == [[0, 0.375], [0.375, 0.375], [0.375, -0.625]]
    assert actual[:3] == actual[3:]


@pytest.mark.parametrize("fault", ["node", "config"])
def test_check_rejects_unsupported_graph(tmp_path, fault):
    plan = compile_plan(project(tmp_path))
    document = json.loads(plan.read_bytes())
    controller = document["compiledController"]
    nodes = controller["plan"]["nodes"]
    if fault == "node":
        nodes[0]["type"] = "obs-unknown"
        controller["runtime"]["requiredNodeTypes"] = sorted({n["type"] for n in nodes})
    else:
        pd = next(n for n in nodes if n["type"] == "proc-pd")
        pd["data"]["unknownGain"] = 1
    plan.write_text(json.dumps(document))
    result = run_cli("check", plan)
    assert result.returncode > 0 and result.stderr


def test_replay_rejects_incomplete_joint_state(tmp_path):
    plan = compile_plan(project(tmp_path))
    result = run_cli("replay", plan, [{"position": [0], "velocity": [0, 0]}])
    assert result.returncode > 0 and result.stderr
    assert not result.stdout.strip()


def imu_project(tmp_path):
    path = project(tmp_path, "floating-arm")
    (path / "controller.py").write_text('''from botlab import PolicyController, Robot, concat, project
project("IMU", control_hz=50, physics_hz=200)
robot = Robot("assets/robot.xml", config={
    "actionDimension": 2, "jointQposOffset": 7, "jointQvelOffset": 6,
    "defaultJointPositions": [0, 0], "actionScale": 1,
})

def create_controller(sim):
    action = concat([robot.base_angular_velocity().at(1), robot.projected_gravity().at(0)]).action()
    return PolicyController(robot, target=action, kp=10, kd=0.5, effort_limit=5)
''')
    return path


def test_gyro_and_gravity_without_onnx(tmp_path):
    rows = feedback("floating-arm")
    rows.append(dict(rows[0], orientation=[0.70714, 0, 0.70714, 0]))
    compare(imu_project(tmp_path), rows)


@pytest.mark.parametrize("missing", ["orientation", "angular_velocity"])
def test_replay_never_substitutes_an_imu_sample(tmp_path, missing):
    plan = compile_plan(imu_project(tmp_path))
    row = feedback("floating-arm")[1]
    del row[missing]
    result = run_cli("replay", plan, [row])
    assert result.returncode > 0 and result.stderr
    assert not result.stdout.strip()
