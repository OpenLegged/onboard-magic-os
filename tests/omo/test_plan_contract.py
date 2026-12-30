import base64
import subprocess
import sys
from types import SimpleNamespace

import pytest
from botlab import open_headless
from botlab._project import PLAN_FILE, load_project
from botlab._release import _compiled_plan
from botlab.control_plan import build_registry
from botlab.hil.artifacts import build_digest
from botlab.hil.protocol import HilError

from omo._errors import AdapterError
from omo._pin import BOTLAB_COMMIT
from omo.manage import Keeper, Refused, pack_archive
from omo.plan_contract import _static_nodes, capabilities, require_target


def document(kind):
    return {"compiledController": {"version": 1, "runtime": {"abi": 1, "requiredNodeTypes": []},
                                   "plan": {"nodes": [{"type": kind}]}}}


def test_status_matches_the_pinned_runtime_registry():
    assert capabilities()["hil"]["nodes"] == sorted(set(build_registry()) - {"proc-python"})


def test_first_status_does_not_load_the_controller_runtime(tmp_path):
    # Use a fresh interpreter so imports in earlier tests cannot hide a cold-start regression.
    probe = """
import sys
from pathlib import Path
from omo.manage import Keeper

status = Keeper(None, Path(sys.argv[1]))._status({})
assert "obs-camera" in status["capabilities"]["control_plan"]["hil"]["nodes"]
assert not {"mujoco", "numba", "botlab._runtime._processors._output",
            "botlab._runtime._tape_kernel"}.intersection(sys.modules)
"""
    subprocess.run([sys.executable, "-c", probe, str(tmp_path)], check=True, timeout=30)


@pytest.mark.parametrize("missing", ["numpy", "mujoco"])
def test_gateway_without_runtime_extras_advertises_no_nodes(monkeypatch, missing):
    monkeypatch.setitem(sys.modules, missing, None)
    _static_nodes.cache_clear()
    try:
        caps = capabilities()
        assert caps["hil"]["nodes"] == caps["real"]["nodes"] == []
        with pytest.raises(AdapterError, match="obs-dof-pos"):
            require_target(document("obs-dof-pos"), "real")
    finally:
        _static_nodes.cache_clear()


def test_targets_check_actual_nodes_before_running():
    caps = capabilities()
    assert caps["sdk_revision"] == BOTLAB_COMMIT
    assert caps["observation_scope"] == "scene-v1"
    assert "obs-camera" in caps["hil"]["nodes"]
    assert "obs-camera" not in caps["real"]["nodes"]
    require_target(document("obs-dof-pos"), "real")
    require_target(document("obs-camera"), "hil")
    with pytest.raises(AdapterError, match="obs-camera"):
        require_target(document("obs-camera"), "real")
    with pytest.raises(AdapterError, match="future"):
        require_target(document("future"), "hil")
    with pytest.raises(AdapterError, match="proc-python"):
        require_target(document("proc-python"), "hil")


def test_real_height_is_optional_only_for_metrics():
    profile = capabilities()["real"]
    assert "obs-base-height" in profile["optional_metric_nodes"]
    assert "obs-base-height" not in profile["nodes"]
    doc = document("obs-base-height")
    graph = doc["compiledController"]["plan"]
    graph["nodes"][0]["id"] = "z"
    graph["nodes"].append({"id": "scaled", "type": "proc-math"})
    graph["nodes"].append({"id": "action", "type": "proc-action-hook"})
    graph["output"] = {"policyActionNodeId": "action"}
    graph["edges"] = [{"source": "z", "target": "scaled"}]
    graph["metrics"] = {"height": {"nodeId": "scaled", "outputSlot": 0}}
    require_target(doc, "real")
    graph["nodes"].append({"id": "other", "type": "obs-base-height"})
    with pytest.raises(AdapterError, match="obs-base-height"):
        require_target(doc, "real")


@pytest.mark.parametrize("kind, output", [
    ("proc-action-hook", {}),
    ("out-mujoco", {}),
    ("proc-signal-send", {}),
    ("proc-pd", {"pdNodeId": "end"}),
    ("proc-math", {"controlNodeId": "end", "kind": "raw"}),
])
def test_real_rejects_height_shared_with_control(kind, output):
    doc = document("obs-base-height")
    graph = doc["compiledController"]["plan"]
    graph["nodes"][0]["id"] = "z"
    graph["nodes"].extend([{"id": "derived", "type": "proc-math"}, {"id": "end", "type": kind}])
    graph["edges"] = [{"source": "z", "target": "derived"}, {"source": "derived", "target": "end"}]
    graph["output"] = output
    graph["metrics"] = {"height": {"nodeId": "z", "outputSlot": 0}}
    require_target(doc, "hil")
    with pytest.raises(AdapterError, match="obs-base-height"):
        require_target(doc, "real")


@pytest.mark.parametrize(("kind", "data"), [
    ("obs-commands", {"poseVelocityCommand": True}),
    ("obs-projected-gravity", {"gravityTargetKind": "body"}),
    ("obs-base-ang-vel", {"targetKind": "body"}),
])
def test_real_measurement_capability_depends_on_configuration(kind, data):
    doc = document(kind)
    doc["compiledController"]["plan"]["nodes"][0]["data"] = data
    require_target(doc, "hil")
    with pytest.raises(AdapterError, match=kind):
        require_target(doc, "real")


def test_abi_and_controller_groups():
    doc = document("obs-constant")
    ctrl = doc["compiledController"]
    ctrl["plan"] = {"controllers": [ctrl["plan"]]}
    require_target(doc, "hil")
    with pytest.raises(AdapterError, match="groups"):
        require_target(doc, "real")
    ctrl["runtime"]["abi"] = 2
    with pytest.raises(AdapterError, match="ABI"):
        require_target(doc, "hil")


@pytest.fixture
def plan_archive(tmp_path):
    """Build an actual static graph, including an identity file and binary model."""
    from tests.controller_sample import CONTROLLER, IDENTITY_ONNX, _pendulum_project
    from tests.omo.test_manage import controller_manifest

    def build(*, simulation_only=False, height=False, stale=None, missing=None, **overrides):
        folder = _pendulum_project(tmp_path / "project", IDENTITY_ONNX)
        (folder / "botlab.identity.json").write_text('{"id":"sample"}')
        source = CONTROLLER
        if simulation_only:
            source = source.replace('robot.commands("gain")', "robot.qpos([0])")
        if height:
            source = source.replace("control=control)", 'control=control, metrics={"height": robot.base_height()})')
        (folder / "controller.py").write_text(source)
        project = load_project(folder)
        files = {name: text.encode() for name, text in project.files.items()}
        files.update({name: (folder / name).read_bytes() for name in project.asset_paths})
        files[PLAN_FILE] = _compiled_plan(project)[1]
        files["manifest.json"] = b"{}"  # Template metadata is excluded by the project loader.
        if missing:
            del files[missing]
        if stale:
            files[stale] += b"\n"
        archive = pack_archive(files.items())
        manifest = controller_manifest(files.items(), data=archive)
        manifest.update(project={"id": "sample", "name": project.manifest["project"]["name"]},
                        project_digest=project.project_digest)
        manifest.update(overrides)
        manifest["build_id"] = build_digest(manifest)
        return manifest, archive

    return build


@pytest.fixture
def keeper(tmp_path):
    manager = Keeper(None, tmp_path / "store")
    yield manager
    manager._store.cancel_stagings(manager._owner)


def upload(keeper, manifest, archive):
    """Exercise the same stage, blob and commit checks as a browser deployment."""
    staging = keeper._upload({"op": "projects.stage", "manifest": manifest})["staging"]
    keeper._upload({"op": "blob.put", "staging": staging, "sha256": manifest["resources"][0]["sha256"],
                    "data": base64.b64encode(archive).decode()})
    keeper._upload({"op": "projects.commit", "staging": staging})


@pytest.mark.parametrize(("simulation_only", "height", "action"), [
    (False, False, 1.0), (True, False, 0.0), (False, True, 1.0), (True, True, 0.0),
])
def test_admitted_build_runs_in_hil_and_checks_real_target(
    tmp_path, keeper, plan_archive, simulation_only, height, action,
):
    manifest, archive = plan_archive(simulation_only=simulation_only, height=height)
    upload(keeper, manifest, archive)
    selection = manifest["project"]["id"], manifest["build_id"]
    hil = SimpleNamespace(name=tmp_path / "hil")
    real = SimpleNamespace(name=tmp_path / "real")
    assert keeper._unpack(*selection, hil, target="hil") == manifest
    with open_headless(hil.name) as run:
        assert (run.control_hz, run.physics_hz) == (manifest["control_hz"], manifest["physics_hz"])
        assert run.step().action.tolist() == [action]
    if simulation_only:
        with pytest.raises(AdapterError, match="obs-qpos"):
            keeper._unpack(*selection, real, current=True, target="real")
    else:
        assert keeper._unpack(*selection, real, current=True, target="real") == manifest


@pytest.mark.parametrize(("change", "reason"), [
    ({"control_hz": 25}, "clock"),
    ({"physics_hz": 400}, "clock"),
    ({"project_digest": "0" * 64}, "projectDigest"),
    ({"missing": "assets/policy.onnx"}, "resource missing"),
    ({"stale": "controller.py"}, "projectDigest"),
    ({"stale": "botlab.identity.json"}, "projectDigest"),
])
def test_commit_requires_plan_to_match_the_deployment_and_text(keeper, plan_archive, change, reason):
    # The tar hash and the build are valid even when the plan no longer matches.
    manifest, archive = plan_archive(**change)
    with pytest.raises(Refused, match=reason):
        upload(keeper, manifest, archive)
    assert keeper._store.list() == []


def test_manager_binds_plan_to_build_and_verifies_archive_again_at_start(tmp_path, keeper, plan_archive):
    manifest, archive = plan_archive()
    with pytest.raises(HilError, match="build SHA-256"):
        upload(keeper, dict(manifest, build_id="0" * 64), archive)
    upload(keeper, manifest, archive)
    # A same-size substitution in storage cannot pass on a previous admission.
    path = keeper._store.object_path(manifest["resources"][0]["sha256"])
    path.write_bytes(archive[:-1] + b"x")
    workspace = SimpleNamespace(name=tmp_path / "run")
    with pytest.raises(HilError, match="resource SHA-256"):
        keeper._unpack(manifest["project"]["id"], manifest["build_id"], workspace)
