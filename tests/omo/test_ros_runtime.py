"""Service environment selection without starting a gateway or a ROS node."""

import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

from omo._cli import main
from omo.ros import runtime, serve
from tests.omo.conftest import hide_ros


@pytest.fixture
def service(monkeypatch):
    hide_ros(monkeypatch)
    for key in ("OMO_ROS_SETUP", "ROS_DISTRO"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setattr(Path, "glob", lambda *_: iter(()))
    monkeypatch.setattr(runtime.os, "execv", Mock(side_effect=SystemExit(0)))
    run = Mock(return_value=0)
    monkeypatch.setattr(serve, "run", run)
    return run


def test_plain_pc_service_needs_no_ros_environment(service, monkeypatch):
    monkeypatch.setattr(runtime, "import_module", Mock(side_effect=AssertionError))
    monkeypatch.setenv("OMO_ROS_SETUP", "unused")
    assert main(["serve"]) == 0
    assert service.call_args.args[0] == ("127.0.0.1", 8766)
    assert service.call_args.kwargs["local"] is True


def test_paired_pc_without_ros_keeps_the_local_connection(service):
    assert main(["serve", "--device", "test"]) == 0
    assert service.call_args.args[0] == ("127.0.0.1", 50060)
    assert service.call_args.kwargs["local"] is True


def test_paired_device_uses_an_already_loaded_runtime(service, monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", object())
    assert main(["serve", "--device", "test"]) == 0
    assert service.call_args.kwargs["local"] is False
    assert service.call_args.kwargs["device"] == "test"
    runtime.os.execv.assert_not_called()


@pytest.mark.parametrize("configured", [True, False])
def test_setup_reenters_explicit_ros_service_once_with_the_parsed_options(
    service, monkeypatch, tmp_path, configured,
):
    setup = tmp_path / "my ros $(literal).bash"
    setup.touch()
    if configured:
        monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
    else:
        monkeypatch.setattr(Path, "glob", lambda *_: iter([setup]))
    root = tmp_path / "botlab $home; untouched"
    inspection = tmp_path / "read only.json"
    monkeypatch.setattr(sys, "argv", ["another-program", "--irrelevant"])
    with pytest.raises(SystemExit, match="0"):
        main(["serve", "--device", "test", "--root", str(root), "--listen", "localhost:4580",
              "--namespace", "/sim", "--timeout", "1.25", "--inspection", str(inspection)])
    service.assert_not_called()
    executable, cmd = runtime.os.execv.call_args.args
    assert executable == cmd[0] == "/bin/bash"
    assert cmd[cmd.index("omo-ros") + 1] == str(setup)
    start = cmd.index(sys.executable)
    assert cmd[start:start+5] == [sys.executable, "-m", "omo", "ros", "serve"]
    assert main(cmd[start+3:]) == 0
    service.assert_called_once_with(("localhost", 4580), root, namespace="/sim", timeout=1.25,
                                    device="test", local=False, inspection=inspection, direct=False,
                                    direct_token_file=None)
    runtime.os.execv.assert_called_once()


@pytest.mark.parametrize("issue", ["broken", "ambiguous", "path", "sourced", "exec"])
def test_misconfigured_ros_does_not_silently_use_local(service, monkeypatch, capsys, tmp_path, issue):
    if issue == "broken":
        missing = ModuleNotFoundError("incompatible ROS Python extension", name="rclpy._rclpy")
        monkeypatch.setattr(runtime, "import_module", Mock(side_effect=missing))
    elif issue == "ambiguous":
        monkeypatch.setattr(Path, "glob", lambda *_: iter([Path("one"), Path("two")]))
    elif issue == "path":
        monkeypatch.setenv("OMO_ROS_SETUP", "relative/path")
    elif issue == "sourced":
        monkeypatch.setenv("ROS_VERSION", "2")
    else:
        setup = tmp_path / "setup.bash"
        setup.touch()
        monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
        runtime.os.execv.side_effect = OSError("cannot execute setup")
    assert main(["serve", "--device", "test"]) == 1
    assert "ROS" in capsys.readouterr().err
    service.assert_not_called()


def test_ros_service_does_not_retry_setup_after_an_unsuccessful_import(monkeypatch, capsys):
    hide_ros(monkeypatch)
    monkeypatch.setattr(runtime.os, "execv", Mock(side_effect=AssertionError))
    monkeypatch.setenv("OMO_ROS_SETUP", "/trusted/board/setup.bash")
    assert main(["ros", "serve", "--device", "test"]) == 1
    assert "ROS 2 is not available" in capsys.readouterr().err


def test_debian_dependencies_stay_behind_the_virtual_environment(monkeypatch):
    monkeypatch.setattr(sys, "path", ["/release/site-packages"])
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setattr(Path, "is_dir", lambda _: True)
    runtime.include_system_packages()
    runtime.include_system_packages()
    assert sys.path == ["/release/site-packages", "/usr/lib/python3/dist-packages"]
