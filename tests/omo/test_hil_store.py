"""The board's HIL release store: controller deployments beside model-service ones.

The locking, staging leases and upload protocol are botlab-python's and tested
there. These cover what ``omo.hil.store.ControllerStore`` adds — a controller
manifest is a manifest: staged, published, listed, read, and kept by garbage
collection — and what ``BoardAgent`` adds around it.
"""
from __future__ import annotations

import base64
import hashlib
import inspect
import json
import multiprocessing
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest
from botlab.hil import artifacts
from botlab.hil.artifacts import build_digest
from botlab.hil.protocol import HilError

from omo.hil.agent import BoardAgent
from omo.hil.store import (
    MAX_CONTROLLER_BYTES,
    MAX_CONTROLLER_FILES,
    ControllerStore,
    dispatch_upload,
    validate_manifest,
)

# Blob validation here is independent of the OMO runtime's archive parser.
DATA = b"controller archive content"
DIGEST = hashlib.sha256(DATA).hexdigest()
PROJECT_DIGEST = hashlib.sha256(b"standard BotLab project digest").hexdigest()
MODEL = (Path(__file__).resolve().parents[1] / "assets" / "identity.onnx").read_bytes()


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


def publish(store, owner, manifest, content=DATA):
    """A controller release the way the page deploys one: staged, then committed."""
    staging = store.stage(manifest, owner)["staging"]
    store.put_blob(staging, manifest["resources"][0]["sha256"], content, owner)
    return store.commit(staging, owner)


class Backend:
    """A model-service target, as the agent's dispatch sees it."""

    def describe(self):
        return {"backend": "onnxruntime", "provider": "test"}

    def load(self, path):
        assert path.read_bytes() == MODEL
        return object(), [{"name": "input", "dtype": "float32", "shape": [1]}], [
            {"name": "output", "dtype": "float32", "shape": [1]}]

    def infer(self, handle, inputs):
        return {"output": inputs["input"]}

    def close(self, handle):
        pass


def artifact():
    digest = hashlib.sha256(MODEL).hexdigest()
    model_path = f"models/{digest}.onnx"
    manifest = {"schema": 1, "project": {"id": "project-one", "name": "Example"},
                "execution_kind": "model-service", "backend": "onnxruntime",
                "project_digest": PROJECT_DIGEST, "control_hz": 50, "physics_hz": 200,
                "models": [{"id": "policy", "sha256": digest, "path": model_path,
                            "size": len(MODEL), "config": {"inputName": "input"}}]}
    manifest["build_id"] = build_digest(manifest)
    return {"manifest": manifest, "files": {model_path: base64.b64encode(MODEL).decode()}}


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
    with pytest.raises(HilError, match="split assets"):
        validate_manifest(manifest)
    # Split content-addressed assets beside the project archive are admitted within the total limits.
    split = controller()
    asset_sha = "b" * 64
    split["resources"].append({
        "kind": "asset",
        "id": "assets/policy.onnx",
        "sha256": asset_sha,
        "path": f"blobs/{asset_sha}",
        "size": 1024,
        "config": {"path": "assets/policy.onnx"},
    })
    split["build_id"] = build_digest(split)
    assert validate_manifest(split) == split
    legacy = artifact()["manifest"]
    legacy.update(execution_kind="controller", backend="omo")
    legacy["build_id"] = build_digest(legacy)
    with pytest.raises(HilError, match="archive"):
        validate_manifest(legacy)


def test_a_build_id_must_match_the_manifest_it_names():
    manifest = controller()
    manifest["project"]["name"] = "renamed after the digest was taken"
    with pytest.raises(HilError, match="SHA-256"):
        validate_manifest(manifest)


def test_model_service_manifests_keep_botlab_pythons_rules():
    """Without a controller deployment in play, the validator is botlab-python's."""
    model = artifact()["manifest"]
    assert validate_manifest(model) is model
    model["project"]["id"] = "not an id!"
    with pytest.raises(HilError, match="Invalid project ID"):
        validate_manifest(model)
    with pytest.raises(HilError, match="Invalid deployment manifest"):
        validate_manifest("controller")


def test_shared_upload_dispatch_and_model_agent_boundaries(tmp_path):
    agent = BoardAgent(tmp_path / "cache", Backend(), root=tmp_path / "shared")
    owner = object()
    store = ControllerStore(agent.store.root)
    assert type(agent.store) is ControllerStore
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
    store = ControllerStore(tmp_path)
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


def test_collection_keeps_the_archive_of_every_controller_release(tmp_path):
    """Garbage collection counts a controller manifest: the archive stays while
    its release or an in-flight staging references it, and goes with the last
    one that did."""
    store = ControllerStore(tmp_path)
    owner = object()
    publish(store, owner, controller("first"))
    second = controller("second")
    publish(store, owner, second)
    archive = store.object_path(DIGEST)
    assert archive.read_bytes() == DATA
    # Cancelling an unrelated upload runs collection: the archive is referenced.
    pending = store.stage(controller("pending"), owner)["staging"]
    store.cancel(pending, owner)
    assert archive.read_bytes() == DATA
    store.remove("project-one", controller("first")["build_id"])
    assert archive.read_bytes() == DATA
    store.remove("project-one")
    assert not archive.exists() and store.list() == []


def test_boot_reaps_a_stale_staging_and_keeps_controller_archives(tmp_path):
    """A crashed uploader's staging is reaped by the next store that opens the
    root, and the collection that follows still sees every controller release."""
    store = ControllerStore(tmp_path)
    publish(store, object(), controller())
    stale = store.staging / ("a" * 32)
    stale.mkdir()
    assert ControllerStore(tmp_path).list() == [store.list()[0]]
    assert not stale.exists()
    assert store.object_path(DIGEST).read_bytes() == DATA


@pytest.mark.parametrize("by_build", [True, False])
def test_prototype_history_is_never_selected_or_deleted(tmp_path, by_build):
    store = ControllerStore(tmp_path)
    folder = store.project_path("project-one")
    (folder / DIGEST).mkdir(parents=True)
    files = [folder / f"{DIGEST}.json", folder / DIGEST / "controller.py", folder / "selected"]
    for path in files:
        path.write_bytes(b"legacy local data")
    assert store.list() == []
    with pytest.raises(HilError, match="not deployed"):
        store.remove("project-one")
    publish(store, object(), controller())
    assert len(store.list()) == 1
    store.remove("project-one", controller()["build_id"] if by_build else None)
    assert all(path.read_bytes() == b"legacy local data" for path in files)
    assert ControllerStore(tmp_path).list() == []


def test_transaction_pins_blob_and_allows_nested_store_calls(tmp_path):
    writer = ControllerStore(tmp_path)
    publish(writer, object(), controller())
    reader = ControllerStore(tmp_path)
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
    store = ControllerStore(root)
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
        store = ControllerStore(tmp_path)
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
            recovered = ControllerStore(tmp_path)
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


# -- the mirror: these bodies are botlab-python's with the validator swapped ---

_MIRRORED = ("manifest", "stage", "staged_manifest", "deploy", "_referenced_shas", "_collect_objects")


@pytest.mark.parametrize("name", _MIRRORED)
def test_the_mirrored_bodies_are_still_what_botlab_python_runs(name):
    """The methods above restate botlab-python's own. When a new botlab-python
    changes one of them, this fails before the change can go unnoticed: bring
    the body in ``omo/hil/store.py`` in line and update the digest here."""
    import hashlib

    from botlab.hil.artifacts import ProjectStore

    source = inspect.getsource(getattr(ProjectStore, name))
    digest = hashlib.sha256(source.encode()).hexdigest()
    assert digest == _MIRRORED_DIGESTS[name], (
        f"botlab-python's ProjectStore.{name} changed; re-sync omo/hil/store.py and this digest"
    )


# SHA-256 of each body as botlab-python 0249e88 has it.
_MIRRORED_DIGESTS = {
    "manifest": "89f80805adf808478733dad4003467a1538d6a25d567d73f60afdd140fc974fc",
    "stage": "64e350b42fadd12341462b77370eeedd5b55b141aed96f1c5cc4fcdeee4ca002",
    "staged_manifest": "b72ed61daefbdb086253c3fe37a916aedff1d4cbca23472be1f1613662bfedc4",
    "deploy": "d594d8eefc8ffb94cdf4bd3690b4b0b4ddad8760daf514bcb85061845da482c8",
    "_referenced_shas": "3a7a2a088eb5ded67a9b7dfb6d20f0de09145a7673d54507ee25ae5488ef9f8c",
    "_collect_objects": "be41a2ae21a782a1feb925be3eea7883ddb6914ac261c59a071e9c60174defc5",
}


def test_omo_store_overrides_exactly_the_mirrored_methods():
    """No other inherited method is replaced: everything else (locking, leases,
    upload, publication, removal) is botlab-python's as it is."""
    from botlab.hil.artifacts import ProjectStore

    ours = {name for name, value in vars(ControllerStore).items()
            if callable(value) and name in dir(ProjectStore)}
    assert ours == set(_MIRRORED) | {"summary"}, ours
