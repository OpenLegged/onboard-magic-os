"""Board-local approval of an exact project's ownership commands, never a web action."""

from __future__ import annotations

import hashlib
import json
import os
import shlex
import stat
import tempfile
from dataclasses import asdict
from pathlib import Path

from botlab.hil.artifacts import PROJECT_ID, ProjectStore

from ._errors import AuthorityError
from .adapter.manifest import MANIFEST_PATH, Ownership, project_ownership


def fingerprint(project_id: str, ownership: Ownership) -> str:
    """Bind approval to the project ID and every effective ownership setting."""
    data = {"project_id": project_id, "ownership": asdict(ownership)}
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
        raise AuthorityError(f"Unsafe ownership approval path {path}")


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


def require_approved(root: Path, project_id: str, ownership: Ownership) -> None:
    """Check the exact parsed profile that will be used, with no commands or I/O to ROS."""
    path = _path(root, project_id)
    try:
        if _approved(path, fingerprint(project_id, ownership)):
            return
    except OSError as error:
        raise AuthorityError(f"Cannot read local ownership approval: {error}") from error
    raise AuthorityError(
        f"Ownership commands not approved or changed. Review on the board with {_command(root, project_id)}"
    )


def review(root: Path, project_id: str, *, approve: str | None, revoke: bool) -> None:
    """Inspect the selected immutable deployment without importing or executing project code."""
    from .manage import _check_archive, _controller

    store = ProjectStore(root)
    path = _path(store.root, project_id)
    with store.transaction():
        if revoke:
            # Revocation must still work after a project is removed or damaged.
            try:
                _private(path.parent, directory=True)
                path.unlink(missing_ok=True)
            except FileNotFoundError:
                pass
            print(f"No local ownership approval for {project_id}.")
            return

        manifest = _controller(store.manifest(project_id, verify_files=True))
        with tempfile.TemporaryDirectory(prefix="omo-review-") as workspace:
            folder = Path(workspace)
            _check_archive(store, manifest, folder)
            ownership = project_ownership(folder / MANIFEST_PATH)
        if ownership is None:
            raise AuthorityError("No complete ownership section in config/sim2real.yaml")

        digest = fingerprint(project_id, ownership)
        approved = _approved(path, digest)
        print(f"Project {project_id}  build {manifest['build_id']}")
        print("Review every command. Approval lets OMO run these commands on the board, "
              "including stopping and restarting controllers. Only approve trusted projects.")
        print("This review runs no commands. Approval covers this project ID and ownership settings across builds.")
        # Preserve argument boundaries and escape terminal control characters in untrusted text.
        print(json.dumps(asdict(ownership), indent=2, ensure_ascii=True))
        print(f"SHA256 {digest}")
        if approve is not None:
            if approve != digest:
                raise AuthorityError("Fingerprint mismatch. Review the current deployment before approving.")
            _save(path, digest)
            approved = True
        print(f"Local approval: {'approved' if approved else 'not approved'}")
        if not approved:
            print(_command(store.root, project_id, "--approve", digest))
