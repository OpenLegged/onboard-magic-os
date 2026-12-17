"""Offline release selection without starting services or downloading packages."""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from omo import _native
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

    def verify(release, *, rollback=False):
        if (release / "content").read_bytes() == b"broken":
            raise ValueError("cannot load")
        return {"version": "0.1.0a1", "packages": {}}

    monkeypatch.setattr(installer, "populate", populate)
    monkeypatch.setattr(installer, "verify", verify)
    return root, args


def run_build(root: Path):
    return subprocess.run([
        sys.executable, "-I", "-S", "-c",
        "import sys; sys.path.insert(0, sys.argv[1])\n" + installer.BUILD, str(root),
    ], capture_output=True, text=True)


def test_offline_build_requires_the_kernel_and_keeps_ros_optional(tmp_path):
    package = tmp_path / "omo"
    package.mkdir()
    (package / "__init__.py").touch()
    (package / "_build_ros.py").write_text("def build(*, optional): assert optional\n")
    build = package / "_build_native.py"
    result = run_build(tmp_path)
    assert result.returncode and "offline builder" in result.stderr
    build.write_text("def build(): raise RuntimeError('no compiler')\n")
    result = run_build(tmp_path)
    assert result.returncode and "no compiler" in result.stderr
    build.write_text("def build(): return None\n")
    result = run_build(tmp_path)
    assert result.returncode and "Missing required OMO C++ kernel" in result.stderr
    build.write_text("def build(): return 'compiled kernel'\n")
    result = run_build(tmp_path)
    assert result.returncode == 0 and "Built compiled kernel" in result.stdout, result.stderr


def test_offline_install_preserves_a_platform_wheels_recorded_kernel(tmp_path):
    package = tmp_path / "omo"
    package.mkdir()
    (package / "__init__.py").touch()
    (package / "_build_native.py").write_text("raise AssertionError('must not rebuild')\n")
    kernel = Path(shutil.copy2(_native.__file__, package))
    dist = tmp_path / "onboard_magic_os-1.0.dist-info"
    dist.mkdir()
    (dist / "METADATA").write_text("Name: onboard-magic-os\nVersion: 1.0\n")
    record = dist / "RECORD"
    record.write_text(f"omo/{kernel.name},,\n")
    result = run_build(tmp_path)
    assert result.returncode and "RECORD" in result.stderr
    digest = base64.urlsafe_b64encode(hashlib.sha256(kernel.read_bytes()).digest()).rstrip(b"=").decode()
    record.write_text(f"omo/{kernel.name},sha256={digest},{kernel.stat().st_size}\n")
    result = run_build(tmp_path)
    assert result.returncode == 0, result.stderr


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
