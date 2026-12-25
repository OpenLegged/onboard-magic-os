"""Local CLI review and storage of lifecycle approvals."""
import base64
import os
import shlex
import stat
import subprocess
from dataclasses import replace

import pytest

from omo._cli import main
from omo._errors import AuthorityError
from omo.adapter.manifest import _validate_profile
from omo.hil.store import ControllerStore
from omo.manage import pack_archive
from omo.ownership_approval import fingerprint, require_approved
from tests.omo.deployment_fixture import deployment_files, ownership_document, write_deployment
from tests.omo.test_manage import PROJECT, controller_manifest

ID = PROJECT["id"]


def deploy(root, doc, *, extra=b""):
    # A review must never import these files, even for an apparently valid controller.
    files = [("main.py", b"raise AssertionError\n"), ("controller.py", b"raise AssertionError\n" + extra)]
    if doc:
        files.extend(deployment_files(doc))
    manifest = controller_manifest(files)
    store = ControllerStore(root)
    path = manifest["resources"][0]["path"]
    store.deploy({"manifest": manifest, "files": {path: base64.b64encode(pack_archive(files)).decode()}})
    store.select(ID, manifest["build_id"])
    return manifest


def cli(root, *args):
    return main(["adapter", "ownership", ID, "--root", str(root), *args])


@pytest.fixture
def deployment(tmp_path):
    root = tmp_path / "board storage"
    doc = ownership_document()
    deploy(root, doc)
    lifecycle = _validate_profile(doc).lifecycle
    return root, lifecycle, fingerprint(ID, lifecycle)


def test_review_approval_and_revocation_do_not_execute_anything(deployment, capsys, monkeypatch):
    root, lifecycle, sha = deployment
    monkeypatch.setattr(subprocess, "Popen", lambda *a, **k: pytest.fail("executed a command"))
    with pytest.raises(AuthorityError, match="omo adapter ownership"):
        require_approved(root, ID, lifecycle)
    assert cli(root) == 0
    text = capsys.readouterr().out
    assert "Review every command" in text and sha in text and "not approved" in text
    for step in (*lifecycle.on_start, *lifecycle.on_stop):
        assert all(arg in text for arg in step.command)
    assert not (root / ".ownership-approvals").exists()

    assert main(shlex.split(text.splitlines()[-1])[1:]) == 0
    require_approved(root, ID, lifecycle)
    record, = (root / ".ownership-approvals").iterdir()
    assert stat.S_IMODE(record.parent.stat().st_mode) == 0o700
    assert stat.S_IMODE(record.stat().st_mode) == 0o600
    assert record.read_text().strip() == sha
    with pytest.raises(AuthorityError):
        require_approved(root, "different", lifecycle)
    assert sha != fingerprint("different", lifecycle)
    assert cli(root, "--revoke") == 0
    assert not record.exists()
    with pytest.raises(AuthorityError):
        require_approved(root, ID, lifecycle)


def test_changed_commands_require_review_of_the_selected_build(deployment, capsys):
    root, original, sha = deployment
    assert cli(root, "--approve", sha) == 0
    unchanged = deploy(root, ownership_document(), extra=b"# different build")
    require_approved(root, ID, original)
    doc = ownership_document()
    doc["lifecycle"]["on_stop"][0]["command"][-1] = "changed"
    changed = _validate_profile(doc).lifecycle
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
    ControllerStore(root).select(ID, unchanged["build_id"])
    with pytest.raises(AuthorityError):
        require_approved(root, ID, original)
    assert cli(root, "--approve", sha) == 0
    require_approved(root, ID, original)


def test_damping_review_shows_output_and_invalidates_on_mapping_change(tmp_path, capsys):
    doc = ownership_document()
    doc["io"]["joint_command"]["topic"] = "/example/joint_command"
    doc["lifecycle"]["on_stop"].insert(0, {"action": "damping", "kd": 1, "duration_s": 0.1})
    deploy(tmp_path, doc)
    plan = write_deployment(tmp_path / "project", doc).lifecycle
    digest = fingerprint(ID, plan)
    assert cli(tmp_path, "--approve", digest) == 0
    review = capsys.readouterr().out
    assert '"damping_topic": "/example/joint_command"' in review
    assert '"damping_joints": 2' in review
    assert plan.damping_profile_sha256 in review
    require_approved(tmp_path, ID, plan)
    doc["joints"]["vendor_map"]["joint1"] = "NewKnee"
    deploy(tmp_path, doc)
    assert cli(tmp_path, "--approve", digest) == 1
    changed = write_deployment(tmp_path / "project", doc).lifecycle
    assert changed.damping_profile_sha256 != plan.damping_profile_sha256
    with pytest.raises(AuthorityError):
        require_approved(tmp_path, ID, changed)


def test_corrupt_archive_cannot_be_approved_but_revocation_still_works(deployment, capsys):
    root, lifecycle, sha = deployment
    assert cli(root, "--approve", sha) == 0
    obj, = (root / "objects").glob("*.bin")
    obj.write_bytes(bytes(obj.stat().st_size))
    assert cli(root, "--approve", sha) == 1
    assert "SHA-256 verification failed" in capsys.readouterr().err
    assert cli(root, "--revoke") == 0
    with pytest.raises(AuthorityError):
        require_approved(root, ID, lifecycle)


@pytest.mark.parametrize("project_id", ["../outside", "a/name", "", "a" * 81])
def test_invalid_id_is_refused(deployment, project_id):
    root, lifecycle, _ = deployment
    with pytest.raises(AuthorityError, match="Invalid project ID"):
        require_approved(root, project_id, lifecycle)
    assert main(["adapter", "ownership", project_id, "--root", str(root), "--revoke"]) == 1


def test_no_profile_cannot_be_approved(tmp_path):
    deploy(tmp_path, None)
    assert cli(tmp_path, "--approve", "a" * 64) == 1
    assert not (tmp_path / ".ownership-approvals").exists()


def test_default_store_and_unfinished_profile(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("HOME", str(tmp_path))
    doc = ownership_document()
    doc["lifecycle"]["on_start"][0]["command"] = None
    deploy(tmp_path / "botlab", doc)
    assert main(["adapter", "ownership", ID]) == 1
    assert "on_start[0].command" in capsys.readouterr().err
    doc = ownership_document()
    doc["lifecycle"]["on_start"][0]["command"].append("spaces \x1b[0m and\nnewlines")
    deploy(tmp_path / "botlab", doc)
    assert main(["adapter", "ownership", ID]) == 0
    text = capsys.readouterr().out
    assert "spaces \\u001b[0m and\\nnewlines" in text
    assert f"omo adapter ownership {ID} --approve" in text


def test_failed_atomic_replacement_preserves_the_previous_approval(deployment, monkeypatch):
    root, original, sha = deployment
    assert cli(root, "--approve", sha) == 0
    doc = ownership_document()
    doc["lifecycle"]["on_start"].reverse()
    changed = _validate_profile(doc).lifecycle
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
    root, lifecycle, sha = deployment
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
        require_approved(root, ID, lifecycle)
    assert cli(root, "--approve", sha) == 1


def test_board_hints_use_the_installed_executable_even_when_not_in_path(deployment, tmp_path, monkeypatch, capsys):
    root, lifecycle, sha = deployment
    monkeypatch.setenv("HOME", str(tmp_path))
    installed = tmp_path / ".omo/runtime/current/bin/omo"
    installed.parent.mkdir(parents=True)
    installed.touch()
    with pytest.raises(AuthorityError) as error:
        require_approved(root, ID, lifecycle)
    assert str(installed) in str(error.value)
    assert cli(root) == 0
    command = shlex.split(capsys.readouterr().out.splitlines()[-1])
    assert command[0] == str(installed) and command[-1] == sha
