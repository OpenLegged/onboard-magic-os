"""Shared HIL release store, controller manifests, and cross-process operations."""
from __future__ import annotations

import base64
import hashlib
import json
import multiprocessing
import threading
from concurrent.futures import ThreadPoolExecutor

import pytest

from botlab.hil import artifacts
from botlab.hil.agent import AgentState
from botlab.hil.artifacts import (
    MAX_CONTROLLER_BYTES,
    MAX_CONTROLLER_FILES,
    ProjectStore,
    build_digest,
    dispatch_upload,
    validate_manifest,
)
from botlab.hil.protocol import HilError
from tests.test_hil_projects import Backend, artifact

# Blob validation here is independent of the OMO runtime's archive parser.
DATA = b"controller archive content"
DIGEST = hashlib.sha256(DATA).hexdigest()
PROJECT_DIGEST = hashlib.sha256(b"standard BotLab project digest").hexdigest()


def controller(name="Example"):
    manifest = {"schema": 1, "project": {"id": "project-one", "name": name},
                "execution_kind": "controller", "backend": "omo",
                "project_digest": PROJECT_DIGEST, "control_hz": 50, "physics_hz": 200,
                "resources": [{"kind": "archive", "id": "project", "sha256": DIGEST,
                               "path": f"blobs/{DIGEST}", "size": len(DATA),
                               "config": {"files": 4}}]}
    manifest["build_id"] = build_digest(manifest)
    return manifest


def package():
    return {"manifest": controller(), "files": {f"blobs/{DIGEST}": base64.b64encode(DATA).decode()}}


@pytest.mark.parametrize(("field", "bad"), [
    ("schema", True), ("backend", "onnxruntime"), ("execution_kind", "model-service"),
    ("control_hz", 50.0), ("control_hz", True), ("control_hz", 0), ("physics_hz", 2.5),
    ("physics_hz", -1), ("project_digest", "absent"), ("resources", []),
    ("resources", None), ("kind", "model"), ("id", "another"), ("path", f"objects/{DIGEST}"),
    ("size", MAX_CONTROLLER_BYTES + 1), ("size", 0), ("size", True),
    ("config", {"files": MAX_CONTROLLER_FILES + 1}), ("config", {"files": 0}),
    ("config", {"files": 1.0}), ("config", {"files": True}), ("config", {}),
    ("config", {"files": 1, "extra": 0}),
])
def test_controller_contract_is_strict(field, bad):
    manifest = controller()
    target = manifest if field in manifest else manifest["resources"][0]
    target[field] = bad
    manifest["build_id"] = build_digest(manifest)
    with pytest.raises(HilError):
        validate_manifest(manifest)


def test_exactly_one_controller_resource_and_no_legacy_models():
    manifest = controller()
    manifest["resources"][0].update(size=MAX_CONTROLLER_BYTES, config={"files": MAX_CONTROLLER_FILES})
    manifest["build_id"] = build_digest(manifest)
    assert validate_manifest(manifest) == manifest
    manifest["resources"].append(dict(manifest["resources"][0], id="other"))
    manifest["build_id"] = build_digest(manifest)
    with pytest.raises(HilError, match="exactly one"):
        validate_manifest(manifest)
    legacy = artifact()["manifest"]
    legacy.update(execution_kind="controller", backend="omo")
    legacy["build_id"] = build_digest(legacy)
    with pytest.raises(HilError, match="archive"):
        validate_manifest(legacy)


def test_shared_upload_dispatch_and_model_agent_boundaries(tmp_path):
    agent = AgentState(tmp_path / "cache", Backend(), root=tmp_path / "shared")
    owner = object()
    store = ProjectStore(agent.store.root)
    original = agent.dispatch(owner, {"op": "projects.deploy", "artifact": artifact()})
    model = original["project"]["releases"][0]
    assert set(model) == {"resources", "created_at", "build_id"}
    request = {"op": "projects.stage", "manifest": controller()}
    for invalid in (request, {"op": "projects.deploy", "artifact": package()}):
        with pytest.raises(HilError, match="backend"):
            agent.dispatch(owner, invalid)
    result = dispatch_upload(store, owner, request)
    staging = result["staging"]
    assert result["missing"] == [{"sha256": DIGEST, "size": len(DATA)}]
    with pytest.raises(HilError, match="another connection"):
        store.staged_manifest(staging, object())
    snapshot = store.staged_manifest(staging, owner)
    snapshot["project"]["name"] = "ignored"
    assert store.staged_manifest(staging, owner) == controller()
    for chunk in (DATA[:2], DATA[2:]):
        sent = dispatch_upload(store, owner, {"op": "blob.put", "staging": staging, "sha256": DIGEST,
                                              "data": base64.b64encode(chunk).decode()})
    assert sent == {"received": len(DATA), "complete": True}
    reply = dispatch_upload(store, owner, {"op": "projects.commit", "staging": staging})
    releases = reply["project"]["releases"]
    assert len(releases) == 2 and model in releases
    saved = next(item for item in releases if item["build_id"] == controller()["build_id"])
    assert saved["name"] == "Example"
    assert saved["execution_kind"] == "controller"
    assert saved["project_digest"] == PROJECT_DIGEST
    assert dispatch_upload(store, owner, request)["already_deployed"]
    assert store.manifest("project-one", verify_files=True) == controller()
    assert agent.dispatch(owner, {"op": "projects.list"})["projects"] == store.list()
    with pytest.raises(HilError, match="backend"):
        agent.dispatch(owner, {"op": "projects.load", "project_id": "project-one"})
    for build in (None, controller()["build_id"]):
        with pytest.raises(HilError, match="through OMO"):
            agent.dispatch(owner, {"op": "projects.remove", "project_id": "project-one",
                                   "build_id": build})
    assert agent.loaded is None
    assert store.current("project-one") == controller()["build_id"]
    loaded = agent.dispatch(owner, {"op": "projects.load", "project_id": "project-one",
                                    "build_id": model["build_id"]})
    assert loaded["loaded"]["build_id"] == model["build_id"]


def test_upload_validation_and_cancellation(tmp_path, monkeypatch):
    store = ProjectStore(tmp_path)
    owner = object()
    sid = dispatch_upload(store, owner, {"op": "projects.stage", "manifest": controller()})["staging"]
    monkeypatch.setattr(artifacts, "MAX_CHUNK_BYTES", 2)
    for invalid in ("", "!", None, "YWJj", "YWJjZA=="):
        with pytest.raises(HilError, match="chunk"):
            dispatch_upload(store, owner, {"op": "blob.put", "staging": sid, "sha256": DIGEST,
                                           "data": invalid})
    with pytest.raises(HilError, match="another connection"):
        dispatch_upload(store, object(), {"op": "projects.cancel", "staging": sid})
    changed = controller("different")
    (store.staging / sid / "manifest.json").write_text(json.dumps(changed))
    with pytest.raises(HilError, match="changed"):
        store.commit(sid, owner)
    assert dispatch_upload(store, owner, {"op": "projects.cancel", "staging": sid})["cancelled"]
    assert not list(store.staging.iterdir())
    with pytest.raises(HilError):
        dispatch_upload(store, owner, {"op": "projects.remove"})


@pytest.mark.parametrize("by_build", [True, False])
def test_prototype_history_is_never_selected_or_deleted(tmp_path, by_build):
    store = ProjectStore(tmp_path)
    folder = store.project_path("project-one")
    (folder / DIGEST).mkdir(parents=True)
    files = [folder / f"{DIGEST}.json", folder / DIGEST / "controller.py", folder / "selected"]
    for path in files:
        path.write_bytes(b"legacy local data")
    assert store.list() == []
    with pytest.raises(HilError, match="not deployed"):
        store.remove("project-one")
    store.deploy(package())
    assert len(store.list()) == 1
    store.remove("project-one", controller()["build_id"] if by_build else None)
    assert all(path.read_bytes() == b"legacy local data" for path in files)
    assert ProjectStore(tmp_path).list() == []


def test_transaction_pins_blob_and_allows_nested_store_calls(tmp_path):
    writer = ProjectStore(tmp_path)
    writer.deploy(package())
    reader = ProjectStore(tmp_path)
    started = threading.Event()

    def remove():
        started.set()
        writer.remove("project-one")

    with ThreadPoolExecutor(max_workers=1) as pool:
        with reader.transaction():
            with writer.transaction():
                assert writer.list() == reader.list()
            pending = pool.submit(remove)
            assert started.wait(5)
            assert reader.manifest("project-one", verify_files=True) == controller()
            assert reader.object_path(DIGEST).read_bytes() == DATA
            assert not pending.done()
        pending.result(timeout=5)
    assert not reader.object_path(DIGEST).exists()


def _parallel_upload(root, connection):
    store = ProjectStore(root)
    owner = object()
    staged = store.stage(controller(), owner)
    sid = staged["staging"]
    store.put_blob(sid, DIGEST, DATA[:2], owner)
    connection.send(sid)
    assert connection.recv() == "resume"
    store.put_blob(sid, DIGEST, DATA[2:], owner)
    connection.send(store.commit(sid, owner)["project"])


@pytest.mark.parametrize("crash", [False, True])
def test_cross_process_staging_recovery_and_gc(tmp_path, crash):
    ctx = multiprocessing.get_context("spawn")
    parent, child = ctx.Pipe()
    process = ctx.Process(target=_parallel_upload, args=(tmp_path, child))
    process.start()
    child.close()
    try:
        assert parent.poll(15)
        sid = parent.recv()
        store = ProjectStore(tmp_path)
        assert (store.staging / sid / f"{DIGEST}.part").read_bytes() == DATA[:2]
        owner = object()
        other = store.stage(controller("other"), owner)["staging"]
        store.put_blob(other, DIGEST, DATA, owner)
        store.commit(other, owner)
        store.remove("project-one")
        # The first process's pending upload is now the only reference.
        assert store.object_path(DIGEST).read_bytes() == DATA
        if crash:
            process.terminate()
            process.join(timeout=10)
            recovered = ProjectStore(tmp_path)
            assert not list(recovered.staging.iterdir())
            assert not list(recovered._leases.iterdir())
            assert not recovered.object_path(DIGEST).exists()
        else:
            parent.send("resume")
            assert parent.poll(15)
            assert store.list() == [parent.recv()]
            process.join(timeout=10)
            assert process.exitcode == 0
            assert store.manifest("project-one", verify_files=True) == controller()
            store.remove("project-one")
            assert not store.object_path(DIGEST).exists()
    finally:
        if process.is_alive():
            process.terminate()
        process.join(timeout=10)
        parent.close()
