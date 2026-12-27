"""Offline ROS transport build and release checks, without loading ROS or starting nodes."""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import sysconfig
from pathlib import Path

import pytest

from omo import _build_ros as builder
from omo import _build_ros1 as ros1
from scripts import install_release as installer
from tests.omo.kernel_stub import build_stub


@pytest.fixture()
def package(tmp_path, monkeypatch):
    for backend in (builder, ros1):
        monkeypatch.setattr(backend, "PACKAGE", tmp_path)
        monkeypatch.setattr(backend, "ROS_ROOT", tmp_path / "ros")
    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    monkeypatch.delenv("CMAKE_PREFIX_PATH", raising=False)
    monkeypatch.delenv("ROS_DISTRO", raising=False)
    return tmp_path


@pytest.mark.parametrize("backend,module,version", [
    (builder, "_ros_native", "ROS 2"), (ros1, "_ros1_native", "ROS 1"),
])
def test_missing_sdk_is_optional_only_for_a_fresh_build(package, capsys, backend, module, version):
    assert backend.build(optional=True) is None
    assert "Skipping" in capsys.readouterr().err
    with pytest.raises(RuntimeError, match=version):
        backend.build()
    (package / (module + sysconfig.get_config_var("EXT_SUFFIX"))).touch()
    with pytest.raises(RuntimeError, match=version):
        backend.build(optional=True)


@pytest.mark.parametrize("backend", [builder, ros1])
def test_never_modify_a_verified_environment(package, monkeypatch, backend):
    (package / "release.json").write_text("{}")
    monkeypatch.setattr(sys, "prefix", str(package))
    with pytest.raises(RuntimeError, match="verified environment"):
        backend.build(optional=True)


def test_select_one_sdk_or_the_active_overlay(package, monkeypatch):
    humble = builder.ROS_ROOT / "humble"
    (humble / "include/rclcpp").mkdir(parents=True)
    assert builder._prefixes() == [humble]
    (builder.ROS_ROOT / "jazzy/include/rclcpp").mkdir(parents=True)
    assert builder._prefixes() == []
    monkeypatch.setenv("ROS_DISTRO", "humble")
    assert builder._prefixes() == [humble]
    workspace = package / "local sdk"
    (workspace / "include/rclcpp").mkdir(parents=True)
    overlay = package / "overlay"
    (overlay / "include/std_msgs").mkdir(parents=True)
    monkeypatch.setenv("AMENT_PREFIX_PATH", os.pathsep.join(map(str, [overlay, workspace, overlay])))
    assert builder._prefixes() == [overlay, workspace]


def test_ros1_requires_one_roscpp_sdk_and_ignores_unrelated_overlays(package, monkeypatch):
    noetic, older = (ros1.ROS_ROOT / name for name in ("noetic", "older"))
    other, overlay = package / "local sdk", package / "overlay"
    (overlay / "include/ros").mkdir(parents=True)
    (ros1.ROS_ROOT / "humble/include/rclcpp").mkdir(parents=True)
    assert not ros1._prefixes()
    for sdk in (noetic, older, other):
        (sdk / "include/ros").mkdir(parents=True)
        (sdk / "include/ros/ros.h").touch()
    assert not ros1._prefixes()
    monkeypatch.setenv("ROS_DISTRO", "noetic")
    assert ros1._prefixes() == [noetic.resolve()]
    monkeypatch.setenv("CMAKE_PREFIX_PATH", os.pathsep.join(map(str, [overlay, other, other])))
    assert ros1._prefixes() == [other.resolve()]
    monkeypatch.setenv("CMAKE_PREFIX_PATH", os.pathsep.join(map(str, [other, noetic])))
    assert not ros1._prefixes()


@pytest.mark.parametrize("failure", ["compiler", "load", None])
@pytest.mark.parametrize("platform", ["linux", "darwin"])
@pytest.mark.parametrize("backend,module,source", [
    (builder, "_ros_native", "ros.cpp"), (ros1, "_ros1_native", "ros1.cpp"),
])
def test_validate_candidate_before_replacing_previous_file(
        package, monkeypatch, failure, platform, backend, module, source):
    sdk = builder.ROS_ROOT / ("noetic" if backend is ros1 else "humble")
    if backend is ros1:
        (sdk / "include/ros").mkdir(parents=True)
        (sdk / "include/ros/ros.h").touch()
    else:
        (sdk / "include/rclcpp/rclcpp").mkdir(parents=True)
    (sdk / "include/std_msgs/std_msgs").mkdir(parents=True)
    (sdk / "include/unrelated").mkdir()
    (sdk / "include/unrelated/features.h").touch()
    (sdk / "lib").mkdir()
    (package / "Python.h").touch()
    monkeypatch.setattr(builder.shutil, "which", lambda _: "/usr/bin/c++")
    monkeypatch.setattr(sysconfig, "get_path", lambda _: str(package))
    monkeypatch.setattr(sysconfig, "get_config_var", {"EXT_SUFFIX": ".test.so"}.get)
    monkeypatch.setattr(sys, "platform", platform)
    key = "LD_LIBRARY_PATH" if platform == "linux" else "DYLD_LIBRARY_PATH"
    monkeypatch.setenv(key, "/other/lib")
    target = package / (module + ".test.so")
    target.write_bytes(b"old")
    commands = []

    def run(argv, *, check, env):
        assert check and target.read_bytes() == b"old"
        assert env[key] == os.pathsep.join([str(sdk / "lib"), "/other/lib"])
        commands.append(argv)
        if len(commands) == 1:
            assert {"-pthread", "-std=c++17", str(package / "native" / source), str(sdk / "include")} <= set(argv)
            assert ("-shared" if platform == "linux" else "-bundle") in argv
            if backend is ros1:
                assert str(sdk / "include/std_msgs") not in argv
            else:
                assert {str(sdk / "include" / sub) for sub in ("rclcpp", "std_msgs")} <= set(argv)
            rpaths = {arg for arg in argv if arg.startswith("-Wl,-rpath,")}
            if platform == "darwin":
                assert rpaths == {f"-Wl,-rpath,{sdk / 'lib'}", "-Wl,-rpath,/usr/lib"}
            else:
                assert not rpaths
            assert str(sdk / "include/unrelated") not in argv
            assert f"-L{sdk / 'lib'}" in argv
            assert {f"-l{name}" for name in backend.LIBRARIES} <= set(argv)
            Path(argv[-1]).write_bytes(b"new")
            if failure == "compiler":
                raise subprocess.CalledProcessError(1, argv)
        else:
            assert "-I" in argv and f"from {module} import open_node" in argv[-2]
            assert argv[-1] == str(Path(commands[0][-1]).parent)
            if failure == "load":
                raise subprocess.CalledProcessError(1, argv)

    monkeypatch.setattr(subprocess, "run", run)
    if failure:
        with pytest.raises(subprocess.CalledProcessError):
            backend.build(optional=True)
        assert target.read_bytes() == b"old"
    else:
        assert backend.build() == target
        assert target.read_bytes() == b"new"
    assert not Path(commands[0][-1]).parent.exists()
    assert os.environ[key] == "/other/lib"


@pytest.mark.parametrize("module", ["_ros_native", "_ros1_native"])
def test_offline_release_checks_ros_digest_without_loading_it(tmp_path, module):
    # Run the installer's actual isolated check against a tiny distribution.
    for name in ("omo", "botlab"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "__init__.py").write_text("__version__ = '1.0'")
    for name in ("mujoco", "numpy", "onnxruntime", "rfc8785", "websockets", "yaml"):
        (tmp_path / f"{name}.py").touch()
    (tmp_path / "omo/_kernel.py").write_text("native = None")
    dist = tmp_path / "onboard_magic_os-1.0.dist-info"
    dist.mkdir()
    (dist / "METADATA").write_text("Name: onboard-magic-os\nVersion: 1.0\n")
    files = dist / "RECORD"
    (tmp_path / "omo/_build_native.py").touch()
    hil = tmp_path / "botlab/hil"
    hil.mkdir()
    (hil / "agent.py").touch()
    files.write_text("omo/_build_native.py,,\nbotlab/hil/agent.py,,\n")

    def check(*, error=None, rollback=False):
        result = subprocess.run([
            sys.executable, "-I", "-S", "-c",
            "import sys; sys.prefix=sys.argv[1]; sys.path.insert(0, sys.prefix)\n" + installer.CHECK,
            str(tmp_path), *(["--rollback"] if rollback else []),
        ], capture_output=True, text=True)
        if error:
            assert result.returncode and error in result.stderr, result.stderr
            return
        assert result.returncode == 0, result.stderr
        return json.loads(result.stdout)

    record = tmp_path / "release.json"
    check(error="Missing required OMO C++ kernel")
    record.write_text(json.dumps({"runtime": {"native_sha256": None}}))
    check(error="Missing required OMO C++ kernel")  # Reinstall cannot reuse this release.
    legacy = check(rollback=True)
    assert "ros_native_sha256" not in legacy and legacy["native_sha256"] is None
    assert "controller_gateway" not in legacy
    (hil / "agent.py").unlink()
    (hil / "protocol.py").write_text("VERSION = 2")
    (hil / "gateway.py").write_text("def make_server(): pass")
    (tmp_path / "omo/gateway.py").write_text("def serve_controller(): pass")
    record.unlink()
    (tmp_path / "stub").mkdir()
    kernel = Path(shutil.copy2(build_stub(tmp_path / "stub"), tmp_path / "omo"))
    check(error="Missing OMO kernel methods")
    (tmp_path / "omo/_kernel.py").write_text("from . import _native as native")
    (tmp_path / "omo/_build_ros.py").touch()
    files.write_text("omo/_build_native.py,,\nomo/_build_ros.py,,\nomo/gateway.py,,\n"
                     "botlab/hil/protocol.py,,\nbotlab/hil/gateway.py,,\n")
    current = check()
    assert current["ros_native_sha256"] is None and current["controller_gateway"] == 2
    previous = check()
    assert previous["ros_native_sha256"] is None and "ros1_native_sha256" not in previous
    if module == "_ros1_native":
        (tmp_path / "omo/_build_ros1.py").touch()
        files.write_text(files.read_text() + "omo/_build_ros1.py,,\n")
        current = check()
        assert current["ros_native_sha256"] is None and current["ros1_native_sha256"] is None
    extension = tmp_path / "omo" / (module + sysconfig.get_config_var("EXT_SUFFIX"))
    extension.write_bytes(b"board-specific binary")
    runtime = check()
    assert runtime["native_sha256"] == installer.sha256(kernel)
    assert runtime[module[1:] + "_sha256"] == installer.sha256(extension)
    record.write_text(json.dumps({"runtime": runtime}))
    assert check() == runtime
    extension.write_bytes(b"tampered")
    check(error=f"changed: {module}")
    extension.unlink()
    check(error=f"changed: {module}")
    kernel.unlink()
    check(error="Missing required OMO C++ kernel", rollback=True)


def test_a_release_built_without_the_kernel_records_no_native_digest(tmp_path):
    for name in ("omo", "botlab"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "__init__.py").write_text("__version__ = '1.0'")
    for name in ("mujoco", "numpy", "onnxruntime", "rfc8785", "websockets", "yaml"):
        (tmp_path / f"{name}.py").touch()
    (tmp_path / "omo/gateway.py").write_text("def serve_controller(): pass")
    (tmp_path / "omo/_build_ros.py").touch()
    hil = tmp_path / "botlab/hil"
    hil.mkdir()
    (hil / "protocol.py").write_text("VERSION = 2")
    (hil / "gateway.py").write_text("def make_server(): pass")
    dist = tmp_path / "onboard_magic_os-1.0.dist-info"
    dist.mkdir()
    (dist / "METADATA").write_text("Name: onboard-magic-os\nVersion: 1.0\n")
    (dist / "RECORD").write_text("omo/_build_ros.py,,\nomo/gateway.py,,\nbotlab/hil/protocol.py,,\nbotlab/hil/gateway.py,,\n")
    result = subprocess.run([
        sys.executable, "-I", "-S", "-c",
        "import sys; sys.prefix=sys.argv[1]; sys.path.insert(0, sys.prefix)\n" + installer.CHECK, str(tmp_path),
    ], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    runtime = json.loads(result.stdout)
    assert "native_sha256" not in runtime and runtime["ros_native_sha256"] is None
