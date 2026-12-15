"""Build the bundled C++ kernels for this interpreter, offline and outside the control loop."""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import sysconfig
import tempfile
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent
SOURCES = ("module.cpp", "graph.cpp", "stateful.cpp", "clip.cpp", "math.cpp", "columns.cpp", "wire.cpp",
           "observations.cpp", "joints.cpp", "joint_state.cpp")


def build(*, optional=False):
    prefix = Path(sys.prefix).resolve()
    if (prefix / "release.json").is_file() and (PACKAGE == prefix or prefix in PACKAGE.parents):
        raise RuntimeError("Install a new OMO release instead of modifying a verified environment")
    compiler = shutil.which("c++")
    include = Path(sysconfig.get_path("include"))
    suffix = sysconfig.get_config_var("EXT_SUFFIX")
    target = PACKAGE / ("_native" + (suffix or ".so"))
    if (not compiler or not (include / "Python.h").is_file()
            or sys.implementation.name != "cpython" or sysconfig.get_config_var("Py_GIL_DISABLED")
            or sys.platform not in ("linux", "darwin")):
        message = "OMO C++ requires Linux or macOS, standard CPython headers and a C++17 compiler"
        if optional and not target.exists():
            print(f"{message}. Using the Python runtime.", file=sys.stderr)
            return None
        raise RuntimeError(message)
    linker = ["-bundle", "-undefined", "dynamic_lookup"] if sys.platform == "darwin" else ["-shared"]
    # Never let an interrupted compile invalidate an existing extension.
    with tempfile.TemporaryDirectory(dir=PACKAGE) as stage:
        candidate = Path(stage) / target.name
        try:
            subprocess.run([
                compiler, "-std=c++17", "-O3", "-ffp-contract=off", "-fPIC", "-fvisibility=hidden",
                "-Wall", "-Wextra", "-I", str(include), "-I", sysconfig.get_path("platinclude"),
                *linker, *(str(PACKAGE / "native" / name) for name in SOURCES), "-o", str(candidate),
            ], check=True)
        except subprocess.CalledProcessError:
            # For example, some boards ship a C++ library with integer-only
            # charconv. Never continue on a failed rebuild or a failed import.
            if not optional or target.exists():
                raise
            print("OMO kernel compilation failed. Using the Python runtime.", file=sys.stderr)
            return None
        subprocess.run([sys.executable, "-I", "-c",
                        "import sys; sys.path.insert(0, sys.argv[1]); "
                        "from _native import (Plan, fill_observations, decode_envelope, pd_columns, "
                        "joint_command, joint_state)",
                        stage], check=True)
        os.replace(candidate, target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--if-available", action="store_true", help="skip if no build tools")
    args = parser.parse_args()
    built = build(optional=args.if_available)
    if built:
        print(f"Built {built}", file=sys.stderr)
