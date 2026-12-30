"""Offline release selection without starting services or downloading packages."""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import subprocess
import sys
import zipfile
from pathlib import Path

import pytest

from omo._pin import REQUIREMENT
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
            "omo": "omo 0.1.0a1" if command[1] == "--version" else "serve --device ID --direct-token-file",
            "botlab": "usage: botlab",
        }[command[0]]

    monkeypatch.setattr(installer.subprocess, "check_output", output)
    checks = []
    monkeypatch.setattr(installer, "check_ort", checks.append)
    assert installer.verify(tmp_path) == metadata
    assert checks == [tmp_path]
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
            "botlab_python-0.4.1-py3-none-any.whl",
            "dependency-1.0-py3-none-any.whl",
            wheel.name,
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


def test_offline_build_keeps_ros_optional_and_builds_no_kernel(tmp_path):
    package = tmp_path / "omo"
    package.mkdir()
    (package / "__init__.py").touch()
    result = run_build(tmp_path)
    assert result.returncode == 0, result.stderr
    assert result.stdout == ""
    for name in ("_build_ros", "_build_ros1"):
        (package / f"{name}.py").write_text("def build(*, optional): assert optional; return __name__\n")
    result = run_build(tmp_path)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == ["Built omo._build_ros", "Built omo._build_ros1"]


@pytest.mark.parametrize("r1", [False, True])
def test_pinned_release_uses_the_controller_gateway_alongside_the_sdk_agent(tmp_path, r1):
    # Exercise the complete isolated check without loading ROS or running a service.
    package, sdk = tmp_path / "omo", tmp_path / "botlab"
    package.mkdir()
    (sdk / "hil").mkdir(parents=True)
    for name in ("mujoco", "numpy", "onnxruntime", "rfc8785", "websockets", "yaml"):
        (tmp_path / f"{name}.py").touch()
    for root in (package, sdk):
        (root / "__init__.py").write_text("__version__ = '1.0'")
    (package / "gateway.py").write_text("def serve_controller(): pass")
    (package / "_pin.py").write_text(
        f"REQUIREMENT = {REQUIREMENT!r}\nBOTLAB_VERSION = '1.0'\n"
        "def verify(): return {'version': BOTLAB_VERSION}\n"
    )
    (sdk / "hil/agent.py").touch()
    (sdk / "hil/gateway.py").write_text("def make_server(): pass")
    protocol = sdk / "hil/protocol.py"
    protocol.write_text("VERSION = 2")
    dist = tmp_path / "onboard_magic_os-1.0.dist-info"
    dist.mkdir()
    (dist / "METADATA").write_text(
        f"Name: onboard-magic-os\nVersion: 1.0\nRequires-Dist: {REQUIREMENT}\n"
    )
    (dist / "entry_points.txt").write_text("[console_scripts]\nomo = omo._cli:main\n")
    (dist / "RECORD").write_text("omo/_pin.py,,\nomo/gateway.py,,\n")
    bp = tmp_path / "botlab_python-1.0.dist-info"
    bp.mkdir()
    (bp / "METADATA").write_text("Name: botlab-python\nVersion: 1.0\n")
    (bp / "entry_points.txt").write_text(
        "[console_scripts]\nbotlab = botlab._cli:main\nbotlab-agent = botlab.hil.agent:main\n"
        "botlab-hil-gateway = botlab.hil.gateway:main\n"
    )

    if r1:
        plugin = tmp_path / "omo_huixi_r1-0.1.0.dist-info"
        plugin.mkdir()
        (plugin / "METADATA").write_text("Name: omo-huixi-r1\nVersion: 0.1.0\n")
        (plugin / "entry_points.txt").write_text("[botlab.inference.backends]\nhuixi = omo_huixi_r1:create_backend\n")
        engine = tmp_path / "omo_huixi_r1/omo-r1-engine"
        engine.parent.mkdir()
        engine.write_bytes(b"native executable")
        engine.chmod(0o755)
        digest = base64.urlsafe_b64encode(hashlib.sha256(engine.read_bytes()).digest()).decode().rstrip("=")
        (plugin / "RECORD").write_text(f"omo_huixi_r1/omo-r1-engine,sha256={digest},{engine.stat().st_size}\n")

    def check():
        return subprocess.run([
            sys.executable, "-I", "-B", "-S", "-c",
            "import sys; sys.prefix=sys.argv[1]; sys.path.insert(0, sys.prefix)\n" + installer.CHECK,
            str(tmp_path),
        ], capture_output=True, text=True)

    result = check()
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)["controller_gateway"] == 2
    assert ("omo-huixi-r1" in json.loads(result.stdout)["packages"]) == r1
    if r1:
        engine.write_bytes(b"damaged")
        result = check()
        assert result.returncode and "Installed file differs from RECORD" in result.stderr
        return
    protocol.write_text("VERSION = 1")
    result = check()
    assert result.returncode and "Expected an OMO controller gateway with HIL v2" in result.stderr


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


def test_optional_r1_wheel_changes_release_identity_and_rolls_back_with_it(offline, monkeypatch):
    root, args = offline
    first = installer.install(root, args)
    plugin = args.wheelhouse / "omo_huixi_r1-0.1.0-py3-none-linux_aarch64.whl"
    plugin.write_bytes(b"plugin")
    calls = []

    def populate(release, candidate, links, args):
        calls.append(release)
        (release / "content").write_bytes((links / plugin.name).read_bytes())

    monkeypatch.setattr(installer, "populate", populate)
    second = installer.install(root, args)
    assert second["changed"] and first["sha256"] == second["sha256"]
    assert plugin.name in (root / "current/dependencies.sha256").read_text()
    assert not installer.install(root, args)["changed"] and len(calls) == 1
    args.wheelhouse_sha256 = json.loads((root / "current/release.json").read_text())["wheelhouse_sha256"]
    plugin.write_bytes(b"tampered")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        installer.install(root, args)
    assert (root / "current/content").read_bytes() == b"plugin"
    installer.activate(root, Path(first["current"]))
    assert (root / "current/content").read_bytes() == b"first"
    assert plugin.name not in (root / "current/dependencies.sha256").read_text()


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


@pytest.mark.parametrize("direct, r1", [(False, False), (True, False), (True, True)])
def test_populate_installs_botlab_with_runtime_extras_then_omo_without_deps(
    tmp_path, monkeypatch, direct, r1
):
    release = tmp_path / "release"
    release.mkdir()
    links = tmp_path / "links"
    links.mkdir()
    wheel = links / "onboard_magic_os-0.1.0a1-py3-none-any.whl"
    own = ("\nRequires-Dist: cryptography>=42; extra == 'runtime'"
           "\nRequires-Dist: Pillow>=10; extra == 'runtime'") if direct else ""
    _omo_stub_wheel(wheel, REQUIREMENT + own)
    botlab = links / "botlab_python-0.4.1-py3-none-any.whl"
    botlab.write_bytes(b"botlab")
    plugin = links / "omo_huixi_r1-0.1.0-py3-none-linux_aarch64.whl"
    if r1:
        plugin.write_bytes(b"plugin")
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
    assert ("cryptography>=42" in botlab_install) is direct
    assert ("Pillow>=10" in botlab_install) is direct  # OMO's own runtime dependencies
    assert f"botlab-python[runtime] @ {botlab.resolve().as_uri()}" in botlab_install
    assert "--no-deps" in omo_install
    assert f"onboard-magic-os @ {wheel.resolve().as_uri()}" in omo_install
    assert (f"omo-huixi-r1 @ {plugin.resolve().as_uri()}" in omo_install) == r1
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


@pytest.mark.parametrize("timeout", [False, True])
def test_ort_probe_fails_closed(tmp_path, monkeypatch, timeout):
    def run(command, **kwargs):
        assert command == [tmp_path / "bin/python", "-I", "-c", installer.ORT_CHECK]
        assert kwargs["check"] and kwargs["timeout"] == 30
        assert "PYTHONPATH" not in kwargs["env"]
        if timeout:
            raise subprocess.TimeoutExpired(command, 30)
        raise subprocess.CalledProcessError(-6, command)

    monkeypatch.setattr(installer.subprocess, "run", run)
    with pytest.raises(ValueError, match="timed out" if timeout else "exit -6"):
        installer.check_ort(tmp_path)


def test_ort_model_runs_in_isolated_python():
    pytest.importorskip("onnxruntime")
    subprocess.run([sys.executable, "-I", "-c", installer.ORT_CHECK], timeout=30, check=True)
