"""Compile botlab-python's control plan loop when the service starts, never for a controller.

Numba compiles the loop once per installation, which takes up to 45 s on a small core. Until
that has succeeded a controller runs its plan through NumPy: the same results, only slower.
"""

from __future__ import annotations

import hashlib
import importlib.util
import os
import platform
import subprocess
import sys
import threading
from importlib import metadata
from pathlib import Path

#: Held while the service compiles. A start waits for it instead of settling for NumPy.
_busy = threading.Lock()


def _marker() -> Path | None:
    """The file that says this installation's loop is compiled. ``None`` without loop or Numba."""
    try:
        spec = importlib.util.find_spec("botlab._runtime._tape_kernel")
        numba = metadata.version("numba")
    except (ImportError, metadata.PackageNotFoundError):
        return None
    if spec is None or spec.origin is None:
        return None
    # Numba drops its cache when the source changes, and keeps one per interpreter and version.
    source = Path(spec.origin)
    key = f"{source}\0{source.stat().st_mtime_ns}\0{numba}\0{platform.python_version()}"
    return Path.home() / ".omo" / "control-loop" / hashlib.sha256(key.encode()).hexdigest()


def ready() -> bool:
    marker = _marker()
    return marker is not None and marker.is_file()


def all_cpus() -> None:
    """The service stays on the small cores. One-time work may use every core."""
    if sys.platform == "linux":
        os.sched_setaffinity(0, range(os.cpu_count() or 1))


def compile_once(cancelled: threading.Event) -> str:
    """Compile the loop unless this installation has done so. Returns a line for the log."""
    with _busy:
        marker = _marker()
        if marker is None:
            return "omo: control plans run through NumPy, the compiled loop needs numba"
        if not marker.is_file():
            process = subprocess.Popen([sys.executable, "-m", "botlab._runtime._tape"], text=True, errors="replace",
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, preexec_fn=all_cpus)
            while True:
                try:
                    output, _ = process.communicate(timeout=0.1)
                    break
                except subprocess.TimeoutExpired:
                    if cancelled.is_set():
                        process.kill()
            if process.returncode:
                reason = (output.strip().splitlines() or [f"exit code {process.returncode}"])[-1]
                return f"omo: control plans run through NumPy: {reason[:300]}"
            marker.parent.mkdir(parents=True, exist_ok=True)
            marker.touch()
        return "omo: control plans run in the compiled loop"


def wait(timeout: float) -> None:
    """Let a compilation that is going on finish."""
    if _busy.acquire(timeout=max(0.0, timeout)):
        _busy.release()
