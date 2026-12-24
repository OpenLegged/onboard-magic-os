"""Test the executable boundary independently of the SDK and Python replay."""

import json
import os
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
BINARY = os.environ.get("OMO_RUNTIME_BIN")
pytestmark = pytest.mark.skipif(not BINARY, reason="set OMO_RUNTIME_BIN to the built omo-runtime")


def run(plan, *args, samples=None):
    return subprocess.run(
        [str(Path(BINARY).resolve()), *args, str(plan)],
        cwd=plan.parent, text=True, input=samples, capture_output=True, timeout=10, check=False,
    )


@pytest.fixture
def arm():
    return json.loads(Path(__file__).with_name("arm.json").read_text())


def check(tmp_path, document, *, valid=False):
    plan = tmp_path / "control-plan.json"
    plan.write_text(json.dumps(document))
    result = run(plan, "check")
    if valid:
        assert result.returncode == 0, result.stderr
    else:
        assert result.returncode == 1 and result.stderr and not result.stdout
    return result


def test_structural_rejection(tmp_path, arm):
    envelope = arm["compiledController"]
    graph = envelope["plan"]
    robot = arm["manifest"]["resources"][0]["config"]
    pd = graph["nodes"][4]["data"]
    edges = graph["edges"]
    for obj, key, invalid in [
        (envelope, "projectDigest", "not-a-digest"),
        (envelope["runtime"], "abi", 2),
        (envelope["runtime"], "requiredNodeTypes", []),
        (arm["manifest"]["runtime"], "controlHz", 0),
        (graph, "robot", "another robot"),
        (graph["output"], "kind", "raw"),
        (graph["output"], "policyActionNodeId", "constant"),
        (graph["nodes"][1], "id", "constant"),
        (graph["nodes"][1], "data", {"endAfterSteps": 5}),
        (edges[0], "source", "missing"),
        (edges[0], "sourcePort", "out-1"),
        (edges[0], "targetPort", "in-2"),
        (edges[2], "targetPort", "in-0"),
        (edges[1], "target", "action"),
        (pd, "ctrlIndices", [1, 0]),
        (pd, "kds", [-1, 0]),
        (pd["kps"], "resource", "unrelated"),
        (pd, "effortLimit", [5]),
        (robot, "actionDimension", 0),
        (robot, "jointNames", ["joint0", "joint0"]),
        (robot["limits"], "position", {"joint0": [2, -2], "joint1": [0, 1]}),
    ]:
        with pytest.MonkeyPatch.context() as patch:
            patch.setitem(obj, key, invalid)
            check(tmp_path, arm)


def test_joint_range_keeps_double_precision(tmp_path, arm):
    config = arm["manifest"]["resources"][0]["config"]
    del config["limits"]
    config["effortLimit"] = [5, 7]
    config["limitPdTargetToJointRange"] = True
    config["jointPositionLimits"] = {"joint0": [-2, 0.1], "joint1": [-0.97, 2]}
    arm["compiledController"]["plan"]["nodes"][0]["data"]["values"] = [0.1, -0.97]
    check(tmp_path, arm, valid=True)
    result = run(tmp_path / "control-plan.json", "replay", samples='{"position":[0,0],"velocity":[0,0]}')
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)["position"] == [0.1, -0.97]
    config["jointPositionLimits"]["joint0"] = [1.00000001, 1]
    assert "inverted joint range" in check(tmp_path, arm).stderr


def test_scene_callbacks_rejected_by_loader(tmp_path, arm):
    arm["manifest"]["resources"].append({"id": "plane", "kind": "scene", "config": {"effects": "scene.py"}})
    check(tmp_path, arm)


def test_json_key_collision(tmp_path, arm):
    path = tmp_path / "control-plan.json"
    path.write_text(json.dumps(arm).replace('"kp":', '"kp": [], "kp":'))
    result = run(path, "check")
    assert result.returncode == 1 and "duplicate" in result.stderr


def test_port_order_is_independent_of_array_order(tmp_path, arm):
    graph = arm["compiledController"]["plan"]
    graph["nodes"].reverse()
    graph["edges"].reverse()
    check(tmp_path, arm, valid=True)
    plan = tmp_path / "control-plan.json"
    sample = '{"position":[0,0],"velocity":[0,0]}'
    result = run(plan, "replay", samples=sample)
    assert result.returncode == 0 and json.loads(result.stdout)["effort"] == [5, -7]


def test_cycles(tmp_path, arm):
    graph = arm["compiledController"]["plan"]
    graph["nodes"][0].update(type="proc-reorder", data={"indices": [0, 1]})
    graph["edges"].append(dict(graph["edges"][0], id="loop", source="action", target="constant"))
    arm["compiledController"]["runtime"]["requiredNodeTypes"][0] = "proc-reorder"
    assert "cycle" in check(tmp_path, arm).stderr


@pytest.mark.parametrize("sample", [
    '{"position":[0,0],"velocity":[0,0],"position":[1,1]}',
    '{"position":[0,0],"velocity":[0,1e100]}',
    '{"position":[0,0],"velocity":[0,0],"orientation":[0,0,0,0]}',
    '{"reset":true,"position":[1,1]}',
])
def test_bad_sample_never_produces_a_command(tmp_path, arm, sample):
    check(tmp_path, arm, valid=True)
    plan = tmp_path / "control-plan.json"
    result = run(plan, "replay", samples=sample)
    assert result.returncode == 1 and "sample 1" in result.stderr and not result.stdout


def test_model_containment_and_optional_onnx_backend(tmp_path, arm):
    graph = arm["compiledController"]["plan"]
    graph["nodes"].insert(1, {"id": "model", "type": "model-onnx", "data": {"resourceId": "inference"}})
    graph["edges"][0]["target"] = "model"
    graph["edges"].append(dict(graph["edges"][0], id="inference", source="model", target="action"))
    arm["compiledController"]["runtime"]["requiredNodeTypes"].append("model-onnx")
    resource = {"id": "inference", "kind": "model", "source": "../outside.onnx"}
    arm["manifest"]["resources"].append(resource)
    assert "invalid model path" in check(tmp_path, arm).stderr
    resource["source"] = "model.onnx"
    path = tmp_path / "model.onnx"
    path.symlink_to(ROOT / "tests/assets/identity.onnx")
    assert "inside the plan directory" in check(tmp_path, arm).stderr
    if os.environ.get("OMO_RUNTIME_ONNX") != "1":
        path.unlink()
        path.write_bytes((ROOT / "tests/assets/identity.onnx").read_bytes())
        assert "ONNX support is disabled" in check(tmp_path, arm).stderr


@pytest.fixture
def limited(arm):
    config = arm["manifest"]["resources"][0]["config"]
    config["limits"] = {
        "position": {"joint1": [-1.5, 1.5], "joint0": [-1, 1]},
        "velocity": [-0.125, 0.125],
        "effort": {"joint1": [-9, 7], "joint0": [-5, 8]},
        "gains": {"kp": {"joint1": [10, 20], "joint0": [0, 10]}, "kd": [0, 0.8], "safe_damping": 4},
        "slew": 6.25,
    }
    return arm, config, arm["compiledController"]["plan"]


def replay(tmp_path, arm, *samples):
    check(tmp_path, arm, valid=True)
    return run(tmp_path / "control-plan.json", "replay", samples="".join(json.dumps(x) + "\n" for x in samples))


def sample(q=0, v=0):
    return {"position": [q, -q], "velocity": [v, -v]}


@pytest.mark.parametrize("top_level", [False, True])
def test_named_limits_resolve_native_order_and_derate_only_motoring(tmp_path, limited, top_level):
    arm, config, _ = limited
    if not top_level:
        # A stale top-level value must not override or invalidate the nested curves.
        config["torqueSpeed"] = {}
    source = config if top_level else config["limits"]
    source["torqueSpeed"] = {
        "joint1": {"max_effort": 6, "rated_speed": 1, "no_load_speed": 5},
        "joint0": {"max_effort": 8, "rated_speed": 2, "no_load_speed": 4},
    }
    # dq_des is zero even when measured velocities are outside limits.velocity.
    result = replay(tmp_path, arm, *(sample(v=v) for v in (0, 3, 5, -6, 0)))
    assert result.returncode == 0, result.stderr
    rows = [json.loads(line) for line in result.stdout.splitlines()]
    assert [r["effort"] for r in rows] == [[5, -6], [4, -3], [0, 0], [5, -6], [5, -6]]
    for row in rows:
        assert row["effort_limit"] == [5, 7]
        assert row["kd"] == [0.5, 0.8]  # safe_damping never replaces working gains.
        assert row["position"] == pytest.approx([0.9, -1.4])


def test_uniform_ranges_scalar_gains_and_explicit_pd_budget(tmp_path, limited):
    arm, config, graph = limited
    config.update(kp=10, kd=0.5)
    config["limits"].update(position=[-6, 6], effort=[-6, 7])
    pd = graph["nodes"][4]["data"]
    graph["nodes"][0]["data"]["values"] = pd["effortLimit"]
    pd["effortLimit"] = [3, 4]
    result = replay(tmp_path, arm, sample())
    assert result.returncode == 0, result.stderr
    row = json.loads(result.stdout)
    assert row["position"] == [6, 6]
    assert row["kp"] == [10, 10] and row["kd"] == [0.5, 0.5]
    assert row["effort_limit"] == row["effort"] == [3, 4]


def test_position_out_of_range_rejected_not_clipped(tmp_path, limited):
    arm, config, graph = limited
    graph["nodes"][0]["data"]["values"] = [1.125, -1.5]
    result = replay(tmp_path, arm, sample())
    assert result.returncode == 1 and not result.stdout
    assert "joint0" in result.stderr and "q_des" in result.stderr and "1.125" in result.stderr
    config["limitPdTargetToJointRange"] = False
    result = replay(tmp_path, arm, sample())
    assert result.returncode == 0 and json.loads(result.stdout)["position"] == [1.125, -1.5]


def test_position_accepts_only_float32_endpoint(tmp_path, limited):
    arm, config, graph = limited
    config["limits"]["position"] = [-0.1, 0.1]
    graph["nodes"][0]["data"]["values"] = [0.1, -0.1]
    result = replay(tmp_path, arm, sample())
    assert result.returncode == 0 and json.loads(result.stdout)["position"] == [0.1, -0.1]
    graph["nodes"][0]["data"]["values"] = [0.10000001, -0.1]
    assert "q_des" in replay(tmp_path, arm, sample()).stderr


@pytest.mark.parametrize("slew", [6.25, {"joint1": 6.25, "joint0": 25}])
def test_slew_uses_target_at_plan_rate_and_clears_on_reset(tmp_path, limited, slew):
    arm, config, graph = limited
    config["limits"]["slew"] = slew
    graph["nodes"].pop(0)
    graph["edges"][0]["source"] = "pd-joint-position"
    arm["compiledController"]["runtime"]["requiredNodeTypes"].remove("obs-constant")
    # At 50 Hz the inclusive step bound is 0.125 rad. A reset starts fresh.
    result = replay(tmp_path, arm, sample(0.5), sample(0.625), {"reset": True}, sample(-0.5), sample(-0.25))
    assert result.returncode == 1 and "sample 5" in result.stderr and "slew" in result.stderr
    assert ("joint1" if isinstance(slew, dict) else "joint0") in result.stderr
    assert len(result.stdout.splitlines()) == 3


@pytest.mark.parametrize(("key", "value"), [
    ("position", [2, -2]), ("position", {"joint0": [0, 1]}), ("velocity", [True, 0]),
    ("velocity", [1, 2]), ("effort", [0, 1]), ("effort", [1.00000001, 1]),
    ("gains", {}), ("gains", {"kd": [-1, 1]}), ("gains", {"kp": [0, 19]}),
    ("gains", {"kd": {"joint1": [0, 1], "extra": [0, 1]}}), ("gains", {"unknown": 1}),
    ("gains", {"safe_damping": 0}), ("gains", {"safe_damping": {"joint0": 2, "joint1": 1}}),
    ("slew", 0), ("slew", False), ("slew", {"joint1": 1}), ("slew", {"joint0": 1, "joint1": -1}),
    ("torqueSpeed", {}), ("torqueSpeed", [1, 2]), ("unknown", 0),
])
def test_invalid_preset_limits(tmp_path, limited, key, value):
    arm, config, _ = limited
    config["limits"][key] = value
    check(tmp_path, arm)


@pytest.mark.parametrize("invalid", [
    {"max_effort": 0}, {"rated_speed": True}, {"no_load_speed": 1}, {"extra": 1},
])
def test_invalid_torque_speed(tmp_path, limited, invalid):
    arm, config, _ = limited
    curve = {"max_effort": 4, "rated_speed": 1, "no_load_speed": 4}
    config["limits"]["torqueSpeed"] = {"joint0": curve, "joint1": {**curve, **invalid}}
    assert "torqueSpeed.joint1" in check(tmp_path, arm).stderr


@pytest.mark.parametrize(("key", "value"), [
    ("limits", {}), ("limits", None), ("jointNames", ["joint0", "joint0"]),
    ("jointNames", [" joint0", "joint1"]), ("jointNames", ["joint0"]), ("kp", [-1, 20]),
    ("kd", 0.9), ("kd", [0.5]),
    ("torqueSpeed", {}), ("limitPdTargetToJointRange", 1),
])
def test_conflicts_and_invalid_preset_even_with_pd_overrides(tmp_path, limited, key, value):
    arm, config, graph = limited
    graph["nodes"][4]["data"].update(kps=[10, 20], kds=[0.1, 0.2], effortLimit=1)
    config[key] = value
    check(tmp_path, arm)


@pytest.mark.parametrize(("key", "value", "field"), [
    ("kps", [10.00000001, 20], "kp"), ("kds", [0.1, 4], "kd"),
    ("effortLimit", [5.5, 7], "tau_min"), ("effortLimit", [5, 7.5], "tau_max"),
])
def test_explicit_pd_must_fit_limits(tmp_path, limited, key, value, field):
    arm, _, graph = limited
    graph["nodes"][4]["data"][key] = value
    assert field in check(tmp_path, arm).stderr


def test_raw_control_never_bypasses_limits(tmp_path, limited):
    arm, _, graph = limited
    graph["output"] = {"kind": "raw", "controlNodeId": "action", "controlOutputSlot": 0}
    assert "only position PD" in check(tmp_path, arm).stderr


def test_unsupported_pd_modes_are_explicit(tmp_path, limited):
    arm, config, graph = limited
    pd = graph["nodes"][4]["data"]
    pd["kdsInputSlot"] = 3
    assert "dynamic PD gains" in check(tmp_path, arm).stderr
    del pd["kdsInputSlot"]
    config["actuatorJointOrder"] = [1, 0]
    pd["ctrlIndices"] = [0, 1]
    assert "nonidentity actuator mapping" in check(tmp_path, arm).stderr


def test_nested_ranges_preserve_implicit_check_and_allow_unbounded_wheels(tmp_path, limited):
    arm, config, graph = limited
    del config["limitPdTargetToJointRange"]
    config["limits"]["position"]["joint1"] = None
    config["jointPositionLimits"] = {"joint1": [-1, 1], "joint0": [-0.5, 0.5]}
    config["effortLimit"] = [1, 2]
    values = graph["nodes"][0]["data"]["values"] = [1.25, -20]
    assert "joint0" in replay(tmp_path, arm, sample()).stderr
    config["limitPdTargetToJointRange"] = False
    result = replay(tmp_path, arm, sample())
    row = json.loads(result.stdout)
    assert row["position"] == values
    assert row["effort_limit"] == [5, 7]
    config["limitPdTargetToJointRange"] = True
    assert "joint0" in replay(tmp_path, arm, sample()).stderr
    values[0] = 0.75
    assert json.loads(replay(tmp_path, arm, sample()).stdout)["position"] == values


def test_top_level_joint_range_requires_explicit_switch(tmp_path, limited):
    arm, config, graph = limited
    del config["limitPdTargetToJointRange"]
    config["jointPositionLimits"] = config["limits"].pop("position")
    values = graph["nodes"][0]["data"]["values"] = [1.25, -2]
    assert json.loads(replay(tmp_path, arm, sample()).stdout)["position"] == values
    config["limitPdTargetToJointRange"] = True
    assert json.loads(replay(tmp_path, arm, sample()).stdout)["position"] == [1, -1.5]


def test_default_joint_positions_reference_prefers_explicit_angles_then_initial_qpos(tmp_path, arm):
    robot = arm["manifest"]["resources"][0]
    config = robot["config"]
    arm["compiledController"]["plan"]["nodes"][0]["data"]["values"] = {
        "$botlab": "default-joint-positions", "resource": robot["id"],
    }
    config.pop("defaultJointPositions", None)
    assert "defaultJointPositions" in check(tmp_path, arm).stderr
    config.update(initialQpos=[3, 0.25], jointQposOffset=1)
    assert "initialQpos too short" in check(tmp_path, arm).stderr
    config["initialQpos"].append(0.5)
    assert json.loads(replay(tmp_path, arm, sample()).stdout)["position"] == [0.25, 0.5]
    config["defaultJointPositions"] = [0, -0.25]
    assert json.loads(replay(tmp_path, arm, sample()).stdout)["position"] == [0, -0.25]
