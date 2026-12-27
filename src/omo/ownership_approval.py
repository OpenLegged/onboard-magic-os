"""Board-local approval of a verified project's exact lifecycle plan."""

from __future__ import annotations

import hashlib
import json
import os
import secrets
import shlex
import stat
import tempfile
from collections.abc import Callable
from dataclasses import asdict, dataclass
from pathlib import Path

from botlab.hil.artifacts import PROJECT_ID

from ._errors import AuthorityError
from .adapter.manifest import MANIFEST_PATH, Lifecycle, project_lifecycle
from .hil.store import ControllerStore


class ApprovalRequired(AuthorityError):
    def __init__(self, root: Path, project_id: str, lifecycle: Lifecycle):
        super().__init__(
            f"Review the new or changed lifecycle steps in BotLab or on this board with {_command(root, project_id)}"
        )
        self.project_id = project_id
        self.lifecycle = lifecycle


@dataclass(frozen=True)
class PendingApproval:
    """One review on a specific live browser connection. Never accept commands from its reply."""

    project_id: str
    build_id: str
    fingerprint: str
    challenge: str

    @classmethod
    def issue(cls, error: ApprovalRequired, build_id: str) -> PendingApproval:
        return cls(error.project_id, build_id, fingerprint(error.project_id, error.lifecycle), secrets.token_hex(32))

    def confirm(self, store: ControllerStore, request: dict, check: Callable[[], None]) -> dict:
        if request != {"op": "ownership.approve", "id": request["id"], **asdict(self)}:
            raise AuthorityError("Review the current lifecycle plan again in BotLab")
        with store.transaction():
            build, lifecycle = _selected(store, self.project_id)
            digest = fingerprint(self.project_id, lifecycle)
            if build != self.build_id or digest != self.fingerprint:
                raise AuthorityError("Project deployment changed. Review it again in BotLab")
            path = _path(store.root, self.project_id)
            _approved(path, digest)  # Check permissions before replacing an earlier approval.
            check()
            _save(path, digest)
        return {"approved": True, "project_id": self.project_id, "build_id": build, "fingerprint": digest}


def fingerprint(project_id: str, lifecycle: Lifecycle) -> str:
    """Bind approval to the project ID and every effective lifecycle setting."""
    data = {"project_id": project_id, "lifecycle": asdict(lifecycle)}
    encoded = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(encoded.encode()).hexdigest()


def _path(root: Path, project_id: str) -> Path:
    if not isinstance(project_id, str) or not PROJECT_ID.fullmatch(project_id):
        raise AuthorityError("Invalid project ID")
    return root / ".ownership-approvals" / f"{project_id}.sha256"


def _private(path: Path, *, directory: bool) -> None:
    info = path.lstat()
    expected = stat.S_IFDIR | 0o700 if directory else stat.S_IFREG | 0o600
    if info.st_mode != expected or info.st_uid != os.getuid() or (not directory and info.st_nlink != 1):
        raise AuthorityError(f"Unsafe lifecycle approval path {path}")


def _approved(path: Path, digest: str) -> bool:
    expected = (digest + "\n").encode()
    try:
        _private(path.parent, directory=True)
        _private(path, directory=False)
        with path.open("rb") as f:
            return f.read(len(expected) + 1) == expected
    except FileNotFoundError:
        return False


def _save(path: Path, digest: str) -> None:
    path.parent.mkdir(mode=0o700, exist_ok=True)
    _private(path.parent, directory=True)
    fd, tmp = tempfile.mkstemp(dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as f:
            f.write((digest + "\n").encode())
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    finally:
        Path(tmp).unlink(missing_ok=True)


def _command(root: Path, project_id: str, *options: str) -> str:
    installed = Path.home() / ".omo/runtime/current/bin/omo"
    argv = [str(installed) if installed.is_file() else "omo", "adapter", "ownership"]
    if root != Path.home() / "botlab":
        argv += ["--root", str(root)]
    if project_id.startswith("-"):
        return shlex.join([*argv, *options, "--", project_id])
    return shlex.join([*argv, project_id, *options])


def require_approved(root: Path, project_id: str, lifecycle: Lifecycle) -> None:
    """Check the exact parsed profile that will be used, with no commands or I/O to ROS."""
    path = _path(root, project_id)
    try:
        if _approved(path, fingerprint(project_id, lifecycle)):
            return
    except OSError as error:
        raise AuthorityError(f"Cannot read local lifecycle approval: {error}") from error
    raise ApprovalRequired(root, project_id, lifecycle)


def _selected(store: ControllerStore, project_id: str) -> tuple[str, Lifecycle]:
    """Read the selected build inside the caller's transaction, without importing project code."""
    from .manage import _check_archive, _controller

    manifest = _controller(store.manifest(project_id, verify_files=True))
    with tempfile.TemporaryDirectory(prefix="omo-review-") as workspace:
        folder = Path(workspace)
        _check_archive(store, manifest, folder, profile_only=True)
        lifecycle = project_lifecycle(folder / MANIFEST_PATH)
    if lifecycle is None:
        raise AuthorityError("No lifecycle steps in config/sim2real.yaml")
    return manifest["build_id"], lifecycle


def review(root: Path, project_id: str, *, approve: str | None, revoke: bool) -> None:
    """Inspect the selected immutable deployment without importing or executing project code."""
    store = ControllerStore(root)
    path = _path(store.root, project_id)
    with store.transaction():
        if revoke:
            # Revocation must still work after a project is removed or damaged.
            try:
                _private(path.parent, directory=True)
                path.unlink(missing_ok=True)
            except FileNotFoundError:
                pass
            print(f"No local lifecycle approval for {project_id}.")
            return

        build, lifecycle = _selected(store, project_id)
        digest = fingerprint(project_id, lifecycle)
        approved = _approved(path, digest)
        print(f"Project {project_id}  build {build}")
        print("Review every command and action. Approval covers HIL and real sessions, "
              "including any real motor damping step. Only approve trusted projects.")
        print("This review runs no commands. Approval covers this project ID and lifecycle settings across builds.")
        # Preserve argument boundaries and escape terminal control characters in untrusted text.
        print(json.dumps(asdict(lifecycle), indent=2, ensure_ascii=True))
        print(f"SHA256 {digest}")
        if approve is not None:
            if approve != digest:
                raise AuthorityError("Fingerprint mismatch. Review the current deployment before approving.")
            _save(path, digest)
            approved = True
        print(f"Local approval: {'approved' if approved else 'not approved'}")
        if not approved:
            print(_command(store.root, project_id, "--approve", digest))
