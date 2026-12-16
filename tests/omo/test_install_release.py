"""Offline release selection without starting services or downloading packages."""
from __future__ import annotations

import argparse
import json
import zipfile
from pathlib import Path

import pytest

from scripts import install_release as installer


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
            "botlab_python-0.4.1-py3-none-any.whl",
            "dependency-1.0-py3-none-any.whl",
            wheel.name,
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


def test_wheelhouse_digest_includes_botlab_and_excludes_omo_releases(offline):
    _, args = offline
    manifest = installer.manifest(installer.dependencies(args.wheelhouse))
    assert len(manifest.splitlines()) == 2
    assert "dependency-1.0" in manifest
    assert "botlab_python-0.4.1" in manifest
    assert "onboard_magic_os" not in manifest


def _omo_stub_wheel(path: Path, requires: str | None) -> None:
    with zipfile.ZipFile(path, "w") as archive:
        archive.writestr(
            "onboard_magic_os-0.1.0a1.dist-info/METADATA",
            "Metadata-Version: 2.1\nName: onboard-magic-os\nVersion: 0.1.0a1\n"
            + (f"Requires-Dist: {requires}\n" if requires else ""),
        )


def test_populate_installs_botlab_with_runtime_extras_then_omo_without_deps(
    tmp_path, monkeypatch
):
    release = tmp_path / "release"
    release.mkdir()
    links = tmp_path / "links"
    links.mkdir()
    wheel = links / "onboard_magic_os-0.1.0a1-py3-none-any.whl"
    _omo_stub_wheel(wheel, "botlab-python @ git+https://github.com/OpenLegged/botlab-python@"
                           + "914d231be928be6392fe8f6c2e12f3365a257cc5")
    botlab = links / "botlab_python-0.4.1-py3-none-any.whl"
    botlab.write_bytes(b"botlab")
    args = argparse.Namespace(uv=None, pip=None)
    calls = []

    class EnvBuilder:
        def __init__(self, **kwargs):
            pass

        def create(self, path):
            pass

    def run(command, **kwargs):
        calls.append(command)

    monkeypatch.setattr(installer.venv, "EnvBuilder", EnvBuilder)
    monkeypatch.setattr(installer.subprocess, "run", run)
    installer.populate(release, wheel, links, args)
    installs = [call for call in calls if "install" in call and "--no-index" in call]
    assert len(installs) == 2
    botlab_install, omo_install = installs
    assert "--no-deps" not in botlab_install
    assert "--only-binary=:all:" in botlab_install
    assert f"botlab-python[runtime] @ {botlab.resolve().as_uri()}" in botlab_install
    assert "--no-deps" in omo_install
    assert f"onboard-magic-os @ {wheel.resolve().as_uri()}" in omo_install
    # Requirement arguments only: paths may contain the repository name.
    assert not any(str(arg).startswith("onboard-magic-os") for arg in botlab_install)
    assert not any(str(arg).startswith("botlab-python") for arg in omo_install)


def test_populate_installs_unmigrated_bundled_botlab_wheel_directly(tmp_path, monkeypatch):
    release = tmp_path / "release"
    release.mkdir()
    links = tmp_path / "links"
    links.mkdir()
    wheel = links / "onboard_magic_os-0.1.0a1-py3-none-any.whl"
    _omo_stub_wheel(wheel, None)
    (links / "dependency-1.0-py3-none-any.whl").write_bytes(b"dependency")
    args = argparse.Namespace(uv=None, pip=None)
    calls = []

    class EnvBuilder:
        def __init__(self, **kwargs):
            pass

        def create(self, path):
            pass

    monkeypatch.setattr(installer.venv, "EnvBuilder", EnvBuilder)
    monkeypatch.setattr(installer.subprocess, "run", lambda command, **kwargs: calls.append(command))
    installer.populate(release, wheel, links, args)
    installs = [call for call in calls if "install" in call and "--no-index" in call]
    assert len(installs) == 1
    assert "--no-deps" not in installs[0]
    assert installs[0][-1] == f"{wheel}[runtime]"
    assert not any("botlab-python" in str(arg) for arg in installs[0])


def test_offline_install_requires_exactly_one_botlab_wheel(tmp_path):
    with pytest.raises(ValueError, match="exactly one botlab_python"):
        installer.botlab_wheel(tmp_path)
    (tmp_path / "botlab_python-0.4.1-py3-none-any.whl").write_bytes(b"one")
    assert installer.botlab_wheel(tmp_path).name == "botlab_python-0.4.1-py3-none-any.whl"
    (tmp_path / "botlab_python-0.4.0-py3-none-any.whl").write_bytes(b"old")
    with pytest.raises(ValueError, match="exactly one botlab_python"):
        installer.botlab_wheel(tmp_path)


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
