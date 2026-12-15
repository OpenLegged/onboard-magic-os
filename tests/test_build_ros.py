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
from omo import _native
from scripts import install_release as installer


@pytest.fixture()
def package(tmp_path, monkeypatch):
    monkeypatch.setattr(builder, "PACKAGE", tmp_path)
    monkeypatch.setattr(builder, "ROS_ROOT", tmp_path / "ros")
    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    monkeypatch.delenv("ROS_DISTRO", raising=False)
    return tmp_path


def test_missing_sdk_is_optional_only_for_a_fresh_build(package, capsys):
    assert builder.build(optional=True) is None
    assert "Skipping" in capsys.readouterr().err
    with pytest.raises(RuntimeError, match="ROS 2"):
        builder.build()
    (package / ("_ros_native" + sysconfig.get_config_var("EXT_SUFFIX"))).touch()
    with pytest.raises(RuntimeError, match="ROS 2"):
        builder.build(optional=True)


def test_never_modify_a_verified_environment(package, monkeypatch):
    (package / "release.json").write_text("{}")
    monkeypatch.setattr(sys, "prefix", str(package))
    with pytest.raises(RuntimeError, match="verified environment"):
        builder.build(optional=True)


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


@pytest.mark.parametrize("failure", ["compiler", "load", None])
def test_validate_candidate_before_replacing_previous_file(package, monkeypatch, failure):
    sdk = builder.ROS_ROOT / "humble"
    (sdk / "include/rclcpp/rclcpp").mkdir(parents=True)
    (sdk / "include/std_msgs/std_msgs").mkdir(parents=True)
    (sdk / "include/unrelated").mkdir()
    (sdk / "include/unrelated/features.h").touch()
    (sdk / "lib").mkdir()
    (package / "Python.h").touch()
    monkeypatch.setattr(builder.shutil, "which", lambda _: "/usr/bin/c++")
    monkeypatch.setattr(sysconfig, "get_path", lambda _: str(package))
    monkeypatch.setattr(sysconfig, "get_config_var", {"EXT_SUFFIX": ".test.so"}.get)
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setenv("LD_LIBRARY_PATH", "/other/lib")
    target = package / "_ros_native.test.so"
    target.write_bytes(b"old")
    commands = []

    def run(argv, *, check, env):
        assert check and target.read_bytes() == b"old"
        assert env["LD_LIBRARY_PATH"] == os.pathsep.join([str(sdk / "lib"), "/other/lib"])
        commands.append(argv)
        if len(commands) == 1:
            assert {"-pthread", "-std=c++17", "-shared", str(package / "native/ros.cpp")} <= set(argv)
            assert {str(sdk / "include" / sub) for sub in ("", "rclcpp", "std_msgs")} <= set(argv)
            assert str(sdk / "include/unrelated") not in argv
            assert f"-L{sdk / 'lib'}" in argv
            assert {f"-l{name}" for name in builder.LIBRARIES} <= set(argv)
            Path(argv[-1]).write_bytes(b"new")
            if failure == "compiler":
                raise subprocess.CalledProcessError(1, argv)
        else:
            assert "-I" in argv and "from _ros_native import open_node" in argv[-2]
            assert argv[-1] == str(Path(commands[0][-1]).parent)
            if failure == "load":
                raise subprocess.CalledProcessError(1, argv)

    monkeypatch.setattr(subprocess, "run", run)
    if failure:
        with pytest.raises(subprocess.CalledProcessError):
            builder.build(optional=True)
        assert target.read_bytes() == b"old"
    else:
        assert builder.build() == target
        assert target.read_bytes() == b"new"
    assert not Path(commands[0][-1]).parent.exists()
    assert os.environ["LD_LIBRARY_PATH"] == "/other/lib"


def test_offline_release_checks_ros_digest_without_loading_it(tmp_path):
    # Run the installer's actual isolated check against a tiny distribution.
    for name in ("omo", "botlab"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "__init__.py").write_text("__version__ = '1.0'")
    for name in ("mujoco", "numpy", "onnxruntime", "websockets", "yaml"):
        (tmp_path / f"{name}.py").touch()
    (tmp_path / "omo/_kernel.py").write_text("native = None")
    dist = tmp_path / "onboard_magic_os-1.0.dist-info"
    dist.mkdir()
    (dist / "METADATA").write_text("Name: onboard-magic-os\nVersion: 1.0\n")
    files = dist / "RECORD"
    (tmp_path / "omo/_build_native.py").touch()
    files.write_text("omo/_build_native.py,,\n")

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
    record.unlink()
    kernel = Path(shutil.copy2(_native.__file__, tmp_path / "omo"))
    check(error="Missing OMO kernel methods")
    (tmp_path / "omo/_kernel.py").write_text("from . import _native as native")
    (tmp_path / "omo/_build_ros.py").touch()
    files.write_text("omo/_build_native.py,,\nomo/_build_ros.py,,\n")
    assert check()["ros_native_sha256"] is None
    extension = tmp_path / "omo" / ("_ros_native" + sysconfig.get_config_var("EXT_SUFFIX"))
    extension.write_bytes(b"board-specific binary")
    runtime = check()
    assert runtime["native_sha256"] == installer.sha256(kernel)
    assert runtime["ros_native_sha256"] == installer.sha256(extension)
    record.write_text(json.dumps({"runtime": runtime}))
    assert check() == runtime
    extension.write_bytes(b"tampered")
    check(error="changed: _ros_native")
    extension.unlink()
    check(error="changed: _ros_native")
    kernel.unlink()
    check(error="Missing required OMO C++ kernel", rollback=True)
