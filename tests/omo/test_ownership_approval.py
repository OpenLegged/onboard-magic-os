"""Only a local review of the selected deployment can approve its ownership commands."""
import base64
import os
import shlex
import stat
import subprocess
from dataclasses import replace

import pytest
import yaml

from botlab.hil.artifacts import ProjectStore
from omo._cli import main
from omo._errors import AuthorityError
from omo.adapter import validate_manifest
from omo.manage import pack_archive
from omo.ownership_approval import fingerprint, require_approved
from tests.omo.conftest import complete_document
from tests.omo.test_manage import PROJECT, controller_manifest

ID = PROJECT["id"]


def deploy(root, doc, *, extra=b""):
    # A review must never import these files, even for an apparently valid controller.
    files = [("main.py", b"raise AssertionError\n"), ("controller.py", b"raise AssertionError\n" + extra)]
    if doc:
        files.append(("config/sim2real.yaml", yaml.safe_dump(doc).encode()))
    manifest = controller_manifest(files)
    store = ProjectStore(root)
    path = manifest["resources"][0]["path"]
    store.deploy({"manifest": manifest, "files": {path: base64.b64encode(pack_archive(files)).decode()}})
    store.select(ID, manifest["build_id"])
    return manifest


def cli(root, *args):
    return main(["adapter", "ownership", ID, "--root", str(root), *args])


@pytest.fixture
def deployment(tmp_path):
    root = tmp_path / "board storage"
    doc = complete_document()
    deploy(root, doc)
    ownership = validate_manifest(doc).ownership
    return root, ownership, fingerprint(ID, ownership)


def test_review_approval_and_revocation_do_not_execute_anything(deployment, capsys, monkeypatch):
    root, ownership, sha = deployment
    monkeypatch.setattr(subprocess, "Popen", lambda *a, **k: pytest.fail("executed a command"))
    with pytest.raises(AuthorityError, match="omo adapter ownership"):
        require_approved(root, ID, ownership)
    assert cli(root) == 0
    text = capsys.readouterr().out
    assert "Review every command" in text and sha in text and "not approved" in text
    for writer in ownership.writers:
        for command in (writer.active_if, writer.stop, writer.start, ownership.acquire.probe):
            assert all(arg in text for arg in command)
    assert not (root / ".ownership-approvals").exists()

    assert main(shlex.split(text.splitlines()[-1])[1:]) == 0
    require_approved(root, ID, ownership)
    record, = (root / ".ownership-approvals").iterdir()
    assert stat.S_IMODE(record.parent.stat().st_mode) == 0o700
    assert stat.S_IMODE(record.stat().st_mode) == 0o600
    assert record.read_text().strip() == sha
    with pytest.raises(AuthorityError):
        require_approved(root, "different", ownership)
    assert sha != fingerprint("different", ownership)
    assert cli(root, "--revoke") == 0
    assert not record.exists()
    with pytest.raises(AuthorityError):
        require_approved(root, ID, ownership)


def test_changed_commands_require_review_of_the_selected_build(deployment, capsys):
    root, original, sha = deployment
    assert cli(root, "--approve", sha) == 0
    unchanged = deploy(root, complete_document(), extra=b"# different build")
    require_approved(root, ID, original)
    doc = complete_document()
    doc["ownership"]["vendor_writers"][1]["start"][-1] = "changed"
    changed = validate_manifest(doc).ownership
    deploy(root, doc)
    capsys.readouterr()
    assert cli(root, "--approve", sha) == 1
    assert "Fingerprint mismatch" in capsys.readouterr().err
    with pytest.raises(AuthorityError):
        require_approved(root, ID, changed)
    assert cli(root, "--approve", fingerprint(ID, changed)) == 0
    require_approved(root, ID, changed)
    with pytest.raises(AuthorityError):
        require_approved(root, ID, replace(changed, command_timeout_s=12.0))
    ProjectStore(root).select(ID, unchanged["build_id"])
    with pytest.raises(AuthorityError):
        require_approved(root, ID, original)
    assert cli(root, "--approve", sha) == 0
    require_approved(root, ID, original)


def test_corrupt_archive_cannot_be_approved_but_revocation_still_works(deployment, capsys):
    root, ownership, sha = deployment
    assert cli(root, "--approve", sha) == 0
    obj, = (root / "objects").glob("*.bin")
    obj.write_bytes(bytes(obj.stat().st_size))
    assert cli(root, "--approve", sha) == 1
    assert "SHA-256 verification failed" in capsys.readouterr().err
    assert cli(root, "--revoke") == 0
    with pytest.raises(AuthorityError):
        require_approved(root, ID, ownership)


@pytest.mark.parametrize("project_id", ["../outside", "a/name", "", "a" * 81])
def test_invalid_id_is_refused(deployment, project_id):
    root, ownership, _ = deployment
    with pytest.raises(AuthorityError, match="Invalid project ID"):
        require_approved(root, project_id, ownership)
    assert main(["adapter", "ownership", project_id, "--root", str(root), "--revoke"]) == 1


def test_no_profile_cannot_be_approved(tmp_path):
    deploy(tmp_path, None)
    assert cli(tmp_path, "--approve", "a" * 64) == 1
    assert not (tmp_path / ".ownership-approvals").exists()


def test_default_store_and_unfinished_profile(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("HOME", str(tmp_path))
    doc = complete_document()
    doc["ownership"]["vendor_writers"][0]["active_if"] = None
    deploy(tmp_path / "botlab", doc)
    assert main(["adapter", "ownership", ID]) == 1
    assert "active_if" in capsys.readouterr().err
    doc = complete_document()
    doc["ownership"]["acquire"]["probe"].append("spaces \x1b[0m and\nnewlines")
    deploy(tmp_path / "botlab", doc)
    assert main(["adapter", "ownership", ID]) == 0
    text = capsys.readouterr().out
    assert "spaces \\u001b[0m and\\nnewlines" in text
    assert f"omo adapter ownership {ID} --approve" in text


def test_failed_atomic_replacement_preserves_the_previous_approval(deployment, monkeypatch):
    root, original, sha = deployment
    assert cli(root, "--approve", sha) == 0
    doc = complete_document()
    doc["ownership"]["resources"] = ["more"]
    changed = validate_manifest(doc).ownership
    deploy(root, doc)

    def interrupt(*args):
        raise OSError("interrupted")

    monkeypatch.setattr(os, "replace", interrupt)
    assert cli(root, "--approve", fingerprint(ID, changed)) == 1
    require_approved(root, ID, original)
    with pytest.raises(AuthorityError):
        require_approved(root, ID, changed)
    assert len(list((root / ".ownership-approvals").iterdir())) == 1


@pytest.mark.parametrize("kind", ["file_mode", "dir_mode", "link", "parent_link", "hard_link"])
def test_unsafe_approval_fails_closed(deployment, kind):
    root, ownership, sha = deployment
    assert cli(root, "--approve", sha) == 0
    record, = (root / ".ownership-approvals").iterdir()
    if kind == "file_mode":
        record.chmod(0o666)
    elif kind == "dir_mode":
        record.parent.chmod(0o755)
    elif kind == "hard_link":
        os.link(record, root / "second")
    else:
        target = record if kind == "link" else record.parent
        target.symlink_to(target.rename(root / "other"))
    with pytest.raises(AuthorityError, match="Unsafe"):
        require_approved(root, ID, ownership)
    assert cli(root, "--approve", sha) == 1


def test_board_hints_use_the_installed_executable_even_when_not_in_path(deployment, tmp_path, monkeypatch, capsys):
    root, ownership, sha = deployment
    monkeypatch.setenv("HOME", str(tmp_path))
    installed = tmp_path / ".omo/runtime/current/bin/omo"
    installed.parent.mkdir(parents=True)
    installed.touch()
    with pytest.raises(AuthorityError) as error:
        require_approved(root, ID, ownership)
    assert str(installed) in str(error.value)
    assert cli(root) == 0
    command = shlex.split(capsys.readouterr().out.splitlines()[-1])
    assert command[0] == str(installed) and command[-1] == sha
