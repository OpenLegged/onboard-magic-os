"""Build the ROS 2 transport against the board's installed C++ SDK, offline."""
from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import sysconfig
import tempfile
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent
ROS_ROOT = Path("/opt/ros")
LIBRARIES = (
    "rclcpp", "rcl", "rcutils", "rmw", "rosidl_runtime_c",
    "rosidl_typesupport_cpp", "rosidl_typesupport_introspection_cpp",
)


def _prefixes() -> list[Path]:
    """Prefer the sourced ROS environment. Never mix SDKs from different distros."""
    paths = os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
    active = [Path(p) for p in paths if Path(p).is_absolute() and (Path(p) / "include").is_dir()]
    if any((p / "include/rclcpp").is_dir() for p in active):
        return list(dict.fromkeys(active))
    distro = os.environ.get("ROS_DISTRO", "")
    if re.fullmatch("[a-z][a-z0-9_]*", distro):
        candidates = [ROS_ROOT / distro]
    else:
        candidates = list(ROS_ROOT.glob("*"))
    roots = [p for p in candidates if (p / "include/rclcpp").is_dir()]
    return roots if len(roots) == 1 else []


def build(*, optional=False) -> Path | None:
    prefix = Path(sys.prefix).resolve()
    if (prefix / "release.json").is_file() and PACKAGE.is_relative_to(prefix):
        raise RuntimeError("Install a new OMO release instead of modifying a verified environment")
    target = PACKAGE / ("_ros_native" + (sysconfig.get_config_var("EXT_SUFFIX") or ".so"))
    roots = _prefixes()
    compiler = shutil.which("c++")
    include = Path(sysconfig.get_path("include"))
    if (not roots or not compiler or not (include / "Python.h").is_file()
            or sys.implementation.name != "cpython" or sysconfig.get_config_var("Py_GIL_DISABLED")
            or sys.platform not in ("linux", "darwin")):
        message = ("OMO native ROS requires a selected ROS 2 C++ SDK, a C++17 compiler "
                   "and standard CPython headers on Linux or macOS")
        if optional and not target.exists():
            print(f"{message}. Skipping the native ROS build.", file=sys.stderr)
            return None
        raise RuntimeError(message)

    # Only add Humble's include/<package>/<package> layout. Unrelated SDK
    # subdirectories may contain features.h and shadow the C library's headers.
    flags = []
    for root in roots:
        headers = root / "include"
        flags.extend(("-isystem", str(headers)))
        for path in sorted(headers.iterdir()):
            if (path / path.name).is_dir():
                flags.extend(("-isystem", str(path)))
    libs = [str(root / "lib") for root in roots if (root / "lib").is_dir()]
    darwin = sys.platform == "darwin"
    linker = ["-bundle", "-undefined", "dynamic_lookup"] if darwin else ["-shared"]
    # A non-interactive SSH install may not have sourced setup.bash. Make its
    # libraries visible just for the build and import check, without an rpath.
    env = os.environ.copy()
    key = "DYLD_LIBRARY_PATH" if darwin else "LD_LIBRARY_PATH"
    env[key] = os.pathsep.join(filter(None, [*libs, env.get(key)]))
    with tempfile.TemporaryDirectory(dir=PACKAGE) as stage:
        candidate = Path(stage) / target.name
        subprocess.run([
            compiler, "-std=c++17", "-O3", "-ffp-contract=off", "-fPIC", "-fvisibility=hidden",
            "-pthread", "-Wall", "-Wextra", "-I", str(include), "-I", sysconfig.get_path("platinclude"),
            *flags, *linker, str(PACKAGE / "native" / "ros.cpp"),
            *(f"-L{path}" for path in libs), *(f"-l{name}" for name in LIBRARIES),
            "-o", str(candidate),
        ], check=True, env=env)
        subprocess.run([sys.executable, "-I", "-c",
                        "import sys; sys.path.insert(0, sys.argv[1]); from _ros_native import open_node",
                        stage], check=True, env=env)
        os.replace(candidate, target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--if-available", action="store_true", help="skip if no ROS SDK or build tools")
    built = build(optional=parser.parse_args().if_available)
    if built:
        print(f"Built {built}", file=sys.stderr)
