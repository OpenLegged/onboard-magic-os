"""Offline release selection without starting services or downloading packages."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import pytest

from scripts import install_release as installer


@pytest.mark.parametrize("legacy", [False, True])
def test_verify_controller_release_and_pre_upgrade_rollback(tmp_path, monkeypatch, legacy):
    metadata = {"version": "0.1.0a1", "packages": {}}
    if not legacy:
        metadata["controller_gateway"] = 2
    commands = []

    def output(command, **kwargs):
        command = [command[0].name, *command[1:]]
        commands.append(command)
        return {
            "python": json.dumps(metadata),
            "omo": "omo 0.1.0a1" if command[1] == "--version" else "serve --device ID",
            "botlab": "usage: botlab",
        }[command[0]]

    monkeypatch.setattr(installer.subprocess, "check_output", output)
    assert installer.verify(tmp_path) == metadata
    assert (["omo", "serve", "--help"] in commands) == (not legacy)


@pytest.fixture()
def offline(tmp_path, monkeypatch):
    root = tmp_path / "runtime"
    (root / "releases").mkdir(parents=True)
    wheels = tmp_path / "wheelhouse"
    wheels.mkdir()
    for name in ("botlab_python-0.4.1", "onboard_magic_os-0.0.1", "dependency-1.0"):
        (wheels / f"{name}-py3-none-any.whl").write_bytes(b"archive")
    wheel = wheels / "onboard_magic_os-0.1.0a1-py3-none-any.whl"
    wheel.write_bytes(b"first")
    args = argparse.Namespace(wheel=wheel, sha256=installer.sha256(wheel), wheelhouse=wheels,
                              wheelhouse_sha256=None, uv=None, pip=None)

    def populate(release: Path, candidate: Path, links: Path, args):
        assert sorted(item.name for item in links.iterdir()) == [
            "dependency-1.0-py3-none-any.whl", wheel.name
        ]
        (release / "content").write_bytes(candidate.read_bytes())

    def verify(release):
        if (release / "content").read_bytes() == b"broken":
            raise ValueError("cannot load")
        return {"version": "0.1.0a1", "packages": {}}

    monkeypatch.setattr(installer, "populate", populate)
    monkeypatch.setattr(installer, "verify", verify)
    return root, args


def test_idempotent_and_reversible_even_with_the_same_version(offline, monkeypatch):
    root, args = offline
    first = installer.install(root, args)
    assert first["changed"] and installer.target(root, "previous") is None
    assert not installer.install(root, args)["changed"]
    args.wheel.write_bytes(b"second")
    args.sha256 = installer.sha256(args.wheel)
    second = installer.install(root, args)
    assert second["changed"] and second["version"] == first["version"]
    assert first["current"] != second["current"]
    assert (root / "current/content").read_bytes() == b"second"
    assert not installer.install(root, args)["changed"]
    assert installer.target(root, "previous") == Path(first["current"])
    monkeypatch.setattr("sys.argv", ["install_release.py", "--root", str(root), "rollback"])
    assert installer.main() == 0
    assert (root / "current/content").read_bytes() == b"first"
    assert installer.target(root, "previous") == Path(second["current"])


@pytest.mark.parametrize("failure", ["wrong_digest", "wrong_wheelhouse", "broken"])
def test_failure_preserves_current_release(offline, failure):
    root, args = offline
    first = installer.install(root, args)
    if failure == "wrong_digest":
        args.sha256 = "deadbeef"
    elif failure == "wrong_wheelhouse":
        args.wheelhouse_sha256 = "f" * 64
    else:
        args.wheel.write_bytes(b"broken")
        args.sha256 = installer.sha256(args.wheel)
    with pytest.raises(ValueError, match="cannot load|SHA-256 mismatch"):
        installer.install(root, args)
    assert installer.target(root, "current") == Path(first["current"])
    assert list((root / "releases").iterdir()) == [Path(first["current"])]
    assert json.loads((root / "current/release.json").read_text())["sha256"] == first["sha256"]


def test_never_overwrite_existing_unmanaged_files(offline):
    root, args = offline
    (root / "current").write_text("unmanaged")
    with pytest.raises(ValueError, match="Refusing to replace"):
        installer.install(root, args)
    assert (root / "current").read_text() == "unmanaged"


def test_rollback_rechecks_environment_before_switching(offline):
    root, args = offline
    first = installer.install(root, args)
    args.wheel.write_bytes(b"second")
    args.sha256 = installer.sha256(args.wheel)
    second = installer.install(root, args)
    (root / "previous/content").write_bytes(b"broken")
    with pytest.raises(ValueError, match="cannot load"):
        installer.activate(root, Path(first["current"]))
    assert installer.target(root, "current") == Path(second["current"])


def test_wheelhouse_digest_excludes_legacy_distributions(offline):
    _, args = offline
    manifest = installer.manifest(installer.dependencies(args.wheelhouse))
    assert len(manifest.splitlines()) == 1
    assert "dependency-1.0" in manifest
    assert "botlab_python" not in manifest
    assert "onboard_magic_os" not in manifest


@pytest.mark.parametrize("has_previous", [False, True])
def test_failed_current_link_switch_preserves_both_releases(offline, monkeypatch, has_previous):
    root, args = offline
    installer.install(root, args)
    if has_previous:
        args.wheel.write_bytes(b"second")
        args.sha256 = installer.sha256(args.wheel)
        installer.install(root, args)
    before = {name: installer.target(root, name) for name in ("current", "previous")}
    replace = installer.os.replace

    def fail_switch(source, dest):
        if dest == root / "current":
            raise OSError("simulated switch failure")
        return replace(source, dest)

    monkeypatch.setattr(installer.os, "replace", fail_switch)
    args.wheel.write_bytes(b"third")
    args.sha256 = installer.sha256(args.wheel)
    with pytest.raises(OSError, match="simulated switch failure"):
        installer.install(root, args)
    assert {name: installer.target(root, name) for name in before} == before
