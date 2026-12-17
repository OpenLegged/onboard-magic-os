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


def build(*, output_dir: Path | None = None) -> Path:
    prefix = Path(sys.prefix).resolve()
    if (prefix / "release.json").is_file() and (PACKAGE == prefix or prefix in PACKAGE.parents):
        raise RuntimeError("Install a new OMO release instead of modifying a verified environment")
    windows = sys.platform == "win32"
    compiler = shutil.which("cl.exe" if windows else "c++")
    include = Path(sysconfig.get_path("include"))
    suffix = sysconfig.get_config_var("EXT_SUFFIX")
    target = (output_dir or PACKAGE) / ("_native" + (suffix or (".pyd" if windows else ".so")))
    if (not compiler or not (include / "Python.h").is_file()
            or sys.implementation.name != "cpython" or sysconfig.get_config_var("Py_GIL_DISABLED")
            or sys.platform not in ("linux", "darwin", "win32")):
        tools = "MSVC cl.exe in Developer PowerShell" if windows else "c++ on Linux or macOS"
        raise RuntimeError(
            "The required OMO C++ kernel needs standard CPython with matching "
            f"development headers (Python.h) and a C++17 compiler ({tools})."
        )
    # Never let an interrupted compile invalidate an existing extension.
    with tempfile.TemporaryDirectory(dir=target.parent) as stage:
        candidate = Path(stage) / target.name
        sources = [str(PACKAGE / "native" / name) for name in SOURCES]
        if windows:
            # Keep MSVC's intermediate object and import library files in staging.
            subprocess.run([
                compiler, "/nologo", "/std:c++17", "/O2", "/fp:strict", "/EHsc", "/MD", "/LD",
                f"/I{include}", *sources, "/link", f"/LIBPATH:{Path(sys.base_prefix) / 'libs'}",
                f"/OUT:{candidate}",
            ], cwd=stage, check=True)
        else:
            linker = ["-bundle", "-undefined", "dynamic_lookup"] if sys.platform == "darwin" else ["-shared"]
            subprocess.run([
                compiler, "-std=c++17", "-O3", "-ffp-contract=off", "-fPIC", "-fvisibility=hidden",
                "-Wall", "-Wextra", "-I", str(include), "-I", sysconfig.get_path("platinclude"),
                *linker, *sources, "-o", str(candidate),
            ], check=True)
        subprocess.run([sys.executable, "-I", "-c",
                        "import sys; sys.path.insert(0, sys.argv[1]); "
                        "from _native import (Plan, fill_observations, decode_envelope, pd_columns, "
                        "joint_command, joint_state)",
                        stage], check=True)
        os.replace(candidate, target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    print(f"Built {build()}", file=sys.stderr)
