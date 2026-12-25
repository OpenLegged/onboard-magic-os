"""Reusing checked controller ranges never shares a writable project tree."""
from __future__ import annotations

import base64
import os
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from botlab.hil.artifacts import build_digest
from botlab.hil.protocol import HilError

from omo import manage
from tests.omo.test_manage import ARM, controller_manifest, pack_archive


@pytest.fixture
def keeper(tmp_path):
    service = manage.Keeper(None, tmp_path / "store")
    yield service
    service.close()


def deploy(keeper, files=ARM, **attributes):
    manifest = dict(controller_manifest(files), **attributes)
    manifest["build_id"] = build_digest(manifest)
    resource, = manifest["resources"]
    keeper._store.deploy({
        "manifest": manifest,
        "files": {resource["path"]: base64.b64encode(pack_archive(files)).decode()},
    })
    return manifest["project"]["id"], manifest["build_id"]


def unpack(keeper, selection, folder, **options):
    return keeper._unpack(*selection, SimpleNamespace(name=folder), **options)


def test_only_a_successful_commit_primes_the_first_start(keeper, tmp_path, monkeypatch):
    manifest, data = controller_manifest(), pack_archive(ARM)
    digest = manifest["resources"][0]["sha256"]
    staging = keeper._upload(dict(op="projects.stage", manifest=manifest))["staging"]
    keeper._upload(dict(op="blob.put", staging=staging, sha256=digest, data=base64.b64encode(data).decode()))
    path = keeper._store.object_path(digest)
    path.write_bytes(data.replace(b"Simulation", b"SimulatioN"))
    request = dict(op="projects.commit", staging=staging)
    with pytest.raises(HilError, match="SHA-256"):
        keeper._upload(request)
    assert not keeper._archives
    path.write_bytes(data)
    keeper._upload(request)
    monkeypatch.setattr(manage, "_read_archive", Mock(side_effect=AssertionError("reparsed the tar")))
    selection = manifest["project"]["id"], manifest["build_id"]
    unpack(keeper, selection, tmp_path / "first")
    for name, content in ARM:
        assert (tmp_path / "first" / name).read_bytes() == content


def test_only_checked_ranges_survive_a_run(keeper, tmp_path, monkeypatch):
    files = [*ARM, ("assets/empty", b""), ("assets/policy.onnx", bytes(range(256)) * 1025)]
    selection = deploy(keeper, files)
    first = tmp_path / "first"
    second = tmp_path / "second"
    unpack(keeper, selection, first)
    (first / "controller.py").write_text("edited")
    (first / "assets/empty").unlink()
    (first / "added").write_text("extra")
    monkeypatch.setattr(manage, "_read_archive", Mock(side_effect=AssertionError("reparsed the tar")))
    unpack(keeper, selection, second)
    assert not (second / "added").exists()
    for name, data in files:
        assert (second / name).read_bytes() == data
        assert not (first / name).exists() or not (first / name).samefile(second / name)
        if os.name != "nt":
            assert (second / name).stat().st_mode & 0o777 == 0o644


def test_cached_index_requires_verified_blob_and_current_selection(keeper, tmp_path):
    selection = deploy(keeper)
    manifest = unpack(keeper, selection, tmp_path / "first", current=True)
    other = deploy(keeper, [*ARM, ("extra.txt", b"x")])
    keeper._store.select(*other)
    with pytest.raises(manage.Refused, match="current deployed build"):
        unpack(keeper, selection, tmp_path / "wrong-build", current=True)
    keeper._store.select(*selection)
    path = keeper._store.object_path(manifest["resources"][0]["sha256"])
    old = path.stat()
    path.write_bytes(path.read_bytes().replace(b"Simulation", b"SimulatioN"))
    os.utime(path, ns=(old.st_atime_ns, old.st_mtime_ns))
    with pytest.raises(HilError, match="SHA-256"):
        unpack(keeper, selection, tmp_path / "corrupt")
    assert not (tmp_path / "corrupt").exists()
    path.unlink()
    with pytest.raises(HilError, match="missing"):
        unpack(keeper, selection, tmp_path / "missing")


def test_profiles_and_failed_target_checks_do_not_authorize_a_full_run(keeper, tmp_path, monkeypatch):
    files = [*ARM, ("config/sim2real.yaml", b"{}"), ("control-plan.json", b"{}")]
    selection = deploy(keeper, files)
    check = Mock(side_effect=[None, manage.Refused("unavailable"), None, None])
    monkeypatch.setattr(manage, "_check_plan", check)
    unpack(keeper, selection, tmp_path / "observe", profile_only=True)
    assert not keeper._archives
    unpack(keeper, selection, tmp_path / "hil")
    with pytest.raises(manage.Refused, match="unavailable"):
        unpack(keeper, selection, tmp_path / "denied", target="real")
    unpack(keeper, selection, tmp_path / "real", target="real")
    unpack(keeper, selection, tmp_path / "real-again", target="real")
    unpack(keeper, selection, tmp_path / "calibration", target="real", profile_only=True)
    assert not (tmp_path / "calibration" / "controller.py").exists()
    # A different build sharing the same archive has its own plan and clock checks.
    another = deploy(keeper, files, control_hz=25)
    unpack(keeper, another, tmp_path / "another", target="real")
    assert [c.args[-1] for c in check.call_args_list] == ["hil", "real", "real", "real"]


def test_index_is_bounded_and_drops_removed_builds(keeper, tmp_path, monkeypatch):
    monkeypatch.setattr(manage, "KEPT_ARCHIVES", 2)
    a, b, c = [deploy(keeper, control_hz=rate) for rate in (50, 60, 70)]
    for i, selection in enumerate([a, b, a, c]):
        unpack(keeper, selection, tmp_path / str(i))
    assert list(keeper._archives) == [a, c]
    keeper._remove(dict(project_id=a[0], build_id=a[1]))
    assert list(keeper._archives) == [c]
    keeper.close()
    assert not keeper._archives


@pytest.mark.parametrize("unsupported", [False, True])
def test_partial_kernel_copy_resumes_at_the_right_offset(keeper, tmp_path, monkeypatch, unsupported):
    selection = deploy(keeper)
    unpack(keeper, selection, tmp_path / "first")

    def short_copy(source, output, count):
        if os.lseek(output, 0, os.SEEK_CUR):
            if unsupported:
                raise OSError("filesystem cannot copy")
            return 0
        return os.write(output, os.read(source, min(3, count)))

    monkeypatch.setattr(os, "copy_file_range", short_copy, raising=False)
    unpack(keeper, selection, tmp_path / "next")
    for name, data in ARM:
        assert (tmp_path / "next" / name).read_bytes() == data


def test_warm_handoff_materializes_only_settings(keeper, tmp_path):
    settings = [("config/runtime.yaml", b"{}"), ("config/sim2real.yaml", b"{}"),
                ("assets/robot.preset.yaml", b"{}")]
    files = [*ARM, *settings, ("assets/model.onnx", b"model")]
    selection = deploy(keeper, files)
    unpack(keeper, selection, tmp_path / "worker")
    run = tmp_path / "run"
    unpack(keeper, selection, run, prepared=True)
    assert {path.relative_to(run).as_posix(): path.read_bytes()
            for path in run.rglob("*") if path.is_file()} == dict(settings)
