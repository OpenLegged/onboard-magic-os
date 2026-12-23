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
        (robot, "effortLimit", [5]),
        (robot, "actionDimension", 0),
        (robot, "jointNames", ["joint0", "joint0"]),
        (robot, "jointPositionLimits", {"joint0": [2, -2], "joint1": [0, 1]}),
    ]:
        with pytest.MonkeyPatch.context() as patch:
            patch.setitem(obj, key, invalid)
            check(tmp_path, arm)


def test_joint_range_keeps_double_precision(tmp_path, arm):
    config = arm["manifest"]["resources"][0]["config"]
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
