"""Exercise both ROS 2 loader branches on builders without an installed ROS SDK."""

import shutil
import subprocess
from pathlib import Path

import pytest


@pytest.mark.parametrize("helpers", [False, True], ids=["foxy", "humble"])
def test_native_typesupport(tmp_path, monkeypatch, helpers):
    compiler = shutil.which("c++")
    if not compiler:
        pytest.skip("requires a C++17 compiler")
    # A sourced Humble workspace must not enable rclcpp helpers in the Foxy probe.
    monkeypatch.delenv("CPATH", raising=False)
    monkeypatch.delenv("CPLUS_INCLUDE_PATH", raising=False)
    source = Path(__file__).with_name("ros_typesupport_fixture.cpp")
    # The fixture supplies the SDK declarations. Header presence selects the actual loader.
    headers = ["rosidl_runtime_c/message_type_support_struct.h"]
    if helpers:
        headers.append("rclcpp/typesupport_helpers.hpp")
    else:
        headers.extend(["rcpputils/find_library.hpp", "rcpputils/shared_library.hpp"])
    for header in headers:
        path = tmp_path / header
        path.parent.mkdir(exist_ok=True)
        path.touch()
    probe = tmp_path / "probe"
    subprocess.run([
        compiler, "-std=c++17", "-Wall", "-Wextra", *(["-DWITH_RCLCPP_HELPERS"] if helpers else []),
        "-I", str(tmp_path), "-I", str(source.parents[2] / "src/omo/native"), str(source), "-o", str(probe),
    ], check=True, timeout=60)
    subprocess.run([str(probe)], check=True, timeout=10)
