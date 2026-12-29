# SPDX-License-Identifier: Apache-2.0
"""Build a Python-ABI-independent plugin on R1, using only local tools and dynamic system libraries."""
import platform
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
PACKAGE = "omo_huixi_r1"
VERSION = "0.1.0"


def build(out):
    if sys.platform != "linux" or platform.machine() != "aarch64":
        raise SystemExit("Run this build on a Huixi R1 board with the system SDK installed")
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        code = root / PACKAGE
        code.mkdir()
        shutil.copyfile(HERE / PACKAGE / "__init__.py", code / "__init__.py")
        shutil.copyfile(HERE / "bridge.cpp", code / "bridge.cpp")
        subprocess.run([
            "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-fvisibility=hidden", "-Wl,-z,defs",
            str(code / "bridge.cpp"), "-o", str(code / "omo-r1-engine"),
            "-lrhinort", "-lHxil",
        ], check=True)
        metadata = root / f"{PACKAGE}-{VERSION}.dist-info"
        metadata.mkdir()
        for name in ("LICENSE", "NOTICE"):
            shutil.copyfile(HERE / name, metadata / name)
        (metadata / "METADATA").write_text(
            f"Metadata-Version: 2.1\nName: omo-huixi-r1\nVersion: {VERSION}\n"
            "License: Apache-2.0\nRequires-Python: >=3.8\nRequires-Dist: numpy\n"
        )
        (metadata / "WHEEL").write_text(
            "Wheel-Version: 1.0\nGenerator: omo-huixi-r1\nRoot-Is-Purelib: false\nTag: py3-none-linux_aarch64\n"
        )
        (metadata / "entry_points.txt").write_text("[botlab.inference.backends]\nhuixi = omo_huixi_r1:create_backend\n")
        subprocess.run([sys.executable, "-m", "wheel", "pack", str(root), "-d", str(out)], check=True)


if __name__ == "__main__":
    build(HERE / "dist")
