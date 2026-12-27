"""The board's HIL release store: botlab-python's, plus controller deployments.

One root (``~/botlab``) keeps every deployment of the device. botlab-python's
:class:`~botlab.hil.artifacts.ProjectStore` validates, lists and garbage
collects only model-service manifests. To it an OMO controller deployment
(``execution_kind=controller``, ``backend=omo``, one project archive) is not a
manifest at all: it cannot be staged or read, and its archive is an object
nobody references, which the store's garbage collection deletes.
:class:`ControllerStore` is that store with the manifest validator replaced, so
both kinds of release are kept, listed and collected correctly.

Only the methods that read a manifest are rewritten here; each one is
botlab-python's own body with the validator swapped, and
``tests/omo/test_hil_store.py`` fails when a body it mirrors changes.
Everything else (the cross-process lock, staging leases, blob upload, release
publication, removal) is inherited.
"""
from __future__ import annotations

import base64
import hashlib
import json
import shutil
import tempfile
import uuid
from contextlib import ExitStack
from functools import wraps
from pathlib import Path

from botlab.hil.artifacts import (
    MAX_RESOURCES_PER_DEPLOYMENT,
    MODEL_KINDS,
    PROJECT_ID,
    STAGING_ID,
    UPLOAD_OPS,
    ProjectStore,
    atomic_json,
    build_digest,
    directory_entries,
    dispatch_upload,
    exclusive_lock,
    file_sha256,
    regular_path,
    resources_of,
)
from botlab.hil.artifacts import validate_manifest as botlab_validate_manifest
from botlab.hil.onnx import require_embedded_tensors
from botlab.hil.protocol import SHA256, HilError

#: What a controller deployment may hold: one archive of the project, optionally
#: accompanied by content-addressed split asset blobs.
MAX_CONTROLLER_BYTES = 512 * 1024 * 1024
MAX_CONTROLLER_FILES = 4096
MAX_ASSET_PATH = 255
CONTROLLER = "controller"
#: The staged-upload operations botlab-python's ``dispatch_upload`` serves;
#: it works on a :class:`ControllerStore` as it is, through the methods below.

__all__ = [
    "CONTROLLER",
    "MAX_CONTROLLER_BYTES",
    "MAX_CONTROLLER_FILES",
    "UPLOAD_OPS",
    "ControllerStore",
    "dispatch_upload",
    "validate_artifact",
    "validate_manifest",
]


def _valid_asset_path(path: object) -> bool:
    if not isinstance(path, str) or not path or len(path) > MAX_ASSET_PATH:
        return False
    if "\\" in path or "\x00" in path or path.startswith("/"):
        return False
    try:
        path.encode("utf-8")
    except UnicodeEncodeError:
        return False
    return not any(part in ("", ".", "..") for part in path.split("/"))


def validate_manifest(value):
    """botlab-python's manifest rules, and beside them the controller deployment.

    A controller manifest carries the same fields as a model-service one. Its
    structural rules (keys, digests, the resource record, ``build_id``) are
    botlab-python's, applied to the same document read as a model service.
    What differs is checked first: the backend, whole-number frequencies,
    one ``archive`` resource named ``project`` with its file count, optional
    content-addressed ``asset`` resources, and the total file/size caps.
    ``omo`` is reserved for controllers: a model-service manifest may not name
    it as its backend.
    """
    if not isinstance(value, dict) or value.get("execution_kind") != CONTROLLER:
        if isinstance(value, dict) and value.get("backend") == "omo":
            # botlab-python takes any backend name here; on this board it names a controller.
            raise HilError("The omo backend requires a controller deployment")
        return botlab_validate_manifest(value)
    if "models" in value or value.get("backend") != "omo":
        raise HilError("Controller deployments require the omo backend and an archive resource")
    for field in ("control_hz", "physics_hz"):
        if type(value.get(field)) is not int or value[field] <= 0:
            raise HilError("Controller frequencies must be positive integers")
    resources = value.get("resources")
    if not isinstance(resources, list) or not 1 <= len(resources) <= MAX_RESOURCES_PER_DEPLOYMENT:
        raise HilError("Controller deployments require a project archive")
    entry = resources[0]
    if not isinstance(entry, dict) or entry.get("kind") != "archive" or entry.get("id") != "project":
        raise HilError("Controller resource must be the project archive")
    config = entry.get("config")
    if (not isinstance(config, dict) or set(config) != {"files"}
            or type(config["files"]) is not int or not 1 <= config["files"] <= MAX_CONTROLLER_FILES):
        raise HilError(f"Controller archive must declare 1–{MAX_CONTROLLER_FILES} files")
    total_files = config["files"]
    total_bytes = entry["size"] if type(entry.get("size")) is int else 0
    asset_paths: set[str] = set()
    for asset in resources[1:]:
        if not isinstance(asset, dict) or asset.get("kind") != "asset":
            raise HilError("Additional controller resources must be split assets")
        asset_config = asset.get("config")
        if (not isinstance(asset_config, dict) or set(asset_config) != {"path"}
                or not _valid_asset_path(asset_config["path"])
                or asset.get("id") != asset_config["path"]):
            raise HilError("Invalid split asset resource path")
        if asset_config["path"] in asset_paths:
            raise HilError(f"Duplicate split asset path {asset_config['path']!r}")
        asset_paths.add(asset_config["path"])
        total_files += 1
        if type(asset.get("size")) is int:
            total_bytes += asset["size"]
    if total_files > MAX_CONTROLLER_FILES:
        raise HilError(f"Controller deployment exceeds {MAX_CONTROLLER_FILES} files")
    if total_bytes > MAX_CONTROLLER_BYTES:
        raise HilError("Controller archive exceeds the 512 MiB limit")
    model = {**value, "execution_kind": "model-service", "backend": "onnxruntime"}
    botlab_validate_manifest({**model, "build_id": build_digest(model)})
    if value.get("build_id") != build_digest(value):
        raise HilError("Deployment build SHA-256 verification failed")
    return value


def _transactional(method):
    @wraps(method)
    def synchronized(self, *args, **kwargs):
        with self.transaction():
            return method(self, *args, **kwargs)

    return synchronized


def _read_manifest(release: Path):
    """botlab-python's release reader, counting a controller manifest too."""
    path = release / "manifest.json"
    if not path.is_file():
        return None
    try:
        return validate_manifest(json.loads(path.read_text()))
    except (HilError, ValueError):
        return None


def validate_artifact(artifact):
    """botlab-python's single-frame artifact check, counting controllers too.

    The body mirrors ``botlab.hil.artifacts.validate_artifact`` with the
    manifest validator swapped for the one above.
    """
    if not isinstance(artifact, dict) or set(artifact) != {"manifest", "files"}:
        raise HilError("Deployment requires a manifest and files")
    manifest = validate_manifest(artifact["manifest"])
    files = artifact["files"]
    specs = {item["path"]: item for item in resources_of(manifest)}
    if not isinstance(files, dict) or set(files) != set(specs):
        raise HilError("Deployment files must exactly match the declared resources")
    decoded = {}
    for path, item in specs.items():
        encoded = files[path]
        if not isinstance(encoded, str) or len(encoded) > ((item["size"] + 2) // 3) * 4:
            raise HilError("Deployment resource size exceeds manifest")
        try:
            content = base64.b64decode(encoded, validate=True)
        except ValueError as exc:
            raise HilError("Invalid deployment base64") from exc
        if len(content) != item["size"] or hashlib.sha256(content).hexdigest() != item["sha256"]:
            raise HilError("Deployment resource SHA-256 verification failed")
        if item["kind"] in MODEL_KINDS:
            require_embedded_tensors(content)
        decoded[path] = content
    return manifest, decoded


class ControllerStore(ProjectStore):
    """The shared release root, keeping model-service and controller releases."""

    # -- the entry points that read a manifest: botlab-python's bodies --------
    # Only the validator differs in each.

    @_transactional
    def manifest(self, project_id, build_id=None, *, verify_files=False):
        build_id = build_id or self.current(project_id)
        release = self.release_path(project_id, build_id)
        path = regular_path(release / "manifest.json")
        if not path.is_file():
            raise HilError("Project release is not deployed")
        manifest = validate_manifest(json.loads(path.read_text()))
        if manifest["project"]["id"] != project_id or manifest["build_id"] != build_id:
            raise HilError("Deployed manifest does not match its release directory")
        if verify_files:
            for entry in resources_of(manifest):
                item = self.blob_path(entry, release)
                if not item.is_file() or item.stat().st_size != entry["size"]:
                    raise HilError("Deployed resource is missing or has changed; redeploy the project")
                if entry["kind"] in MODEL_KINDS:
                    content = item.read_bytes()
                    if hashlib.sha256(content).hexdigest() != entry["sha256"]:
                        raise HilError("Deployed resource SHA-256 verification failed")
                    require_embedded_tensors(content)
                elif file_sha256(item) != entry["sha256"]:
                    raise HilError("Deployed resource SHA-256 verification failed")
        return manifest

    @_transactional
    def stage(self, manifest, owner):
        """Open a staged deployment: validate the manifest, list missing blobs."""
        manifest = validate_manifest(manifest)
        if self.release_path(manifest["project"]["id"], manifest["build_id"]).exists():
            self.manifest(manifest["project"]["id"], manifest["build_id"], verify_files=True)
            self._repair_metadata(manifest["project"]["id"], manifest["build_id"], manifest)
            return {"already_deployed": True, "project": self.summary(manifest["project"]["id"])}
        missing, listed = [], set()
        for entry in resources_of(manifest):
            digest = entry["sha256"]
            if digest in listed:
                continue
            listed.add(digest)
            shared = self.object_path(digest)
            if not shared.is_file() or shared.stat().st_size != entry["size"]:
                missing.append({"sha256": digest, "size": entry["size"]})
        staging_id = uuid.uuid4().hex
        staging = regular_path(self.staging / staging_id)
        staging.mkdir()
        with ExitStack() as lease:
            lease.enter_context(exclusive_lock(self._leases / staging_id, wait=True))
            atomic_json(staging / "manifest.json", manifest)
            self.stagings[staging_id] = {"owner": owner, "manifest": manifest,
                                         "received": {}, "lease": lease.pop_all()}
        return {"staging": staging_id, "missing": missing}

    @_transactional
    def deploy(self, artifact):
        """Single-frame deployment: validate, store blobs, publish the release."""
        manifest, files = validate_artifact(artifact)
        for content in files.values():
            self._write_blob(content, hashlib.sha256(content).hexdigest())
        staging = Path(tempfile.mkdtemp(prefix="deploy-", dir=self.staging))
        try:
            atomic_json(staging / "manifest.json", manifest)
            already = self.release_path(manifest["project"]["id"], manifest["build_id"]).exists()
            if already:
                self.manifest(manifest["project"]["id"], manifest["build_id"], verify_files=True)
                self._repair_metadata(manifest["project"]["id"], manifest["build_id"], manifest)
            else:
                self._finish_release(staging, manifest)
        finally:
            if staging.exists():
                shutil.rmtree(staging)
        return {"project": self.summary(manifest["project"]["id"]), "already_deployed": already}

    @_transactional
    def staged_manifest(self, staging_id, owner):
        """Return a fresh, validated manifest for this connection's pending upload."""
        record = self._staging_record(staging_id, owner)
        path = regular_path(self.staging / staging_id / "manifest.json")
        manifest = validate_manifest(json.loads(path.read_text(encoding="utf-8")))
        if manifest["build_id"] != record["manifest"]["build_id"]:
            raise HilError("Deployment staging manifest changed during upload")
        return manifest

    # -- listing and collection: a controller release is a release -----------

    @_transactional
    def summary(self, project_id):
        """botlab-python's summary. A controller release also says what it is,
        so a page tells it from a model-service build of the same project."""
        folder = self.project_path(project_id)
        releases = []
        for release in sorted(directory_entries(folder / "releases")):
            if not SHA256.fullmatch(release.name):
                continue
            manifest = self.manifest(project_id, release.name)
            deployed = regular_path(release / ".deployment.json")
            item = {"build_id": release.name, "resources": resources_of(manifest),
                    "created_at": json.loads(deployed.read_text())["created_at"]}
            if manifest["execution_kind"] == CONTROLLER:
                item.update(execution_kind=CONTROLLER, project_digest=manifest["project_digest"],
                            name=manifest["project"]["name"])
            releases.append(item)
        releases.sort(key=lambda item: item["created_at"], reverse=True)
        current = self.current(project_id)
        manifest = self.manifest(project_id, current)
        return {"id": project_id, "name": manifest["project"]["name"],
                "current_build_id": current, "releases": releases, "state": "deployed"}

    def _referenced_shas(self):
        referenced = set()
        for folder in self.projects.iterdir():
            if not PROJECT_ID.fullmatch(folder.name) or not folder.is_dir():
                continue
            for release in directory_entries(folder / "releases"):
                manifest = _read_manifest(release)
                if manifest is not None:
                    referenced.update(item["sha256"] for item in resources_of(manifest))
        return referenced

    def _collect_objects(self):
        """Delete shared blobs neither a release nor an active staging references."""
        referenced = self._referenced_shas()
        for staging in self.staging.iterdir():
            if STAGING_ID.fullmatch(staging.name):
                manifest = _read_manifest(staging)
                if manifest is not None:
                    referenced.update(item["sha256"] for item in resources_of(manifest))
        for blob in directory_entries(self.objects):
            if (blob.is_file() and blob.suffix == ".bin" and SHA256.fullmatch(blob.stem)
                    and blob.stem not in referenced):
                blob.unlink()
