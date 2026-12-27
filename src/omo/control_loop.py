"""Compile botlab-python's control plan loop when the service starts, never for a controller.

Numba compiles it once per installation, which can take minutes on a small core. No controller
starts before that has succeeded (``require``): there is no slower path to run in its place.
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

from ._errors import OmoError

#: Held while the service compiles. A simulation's start waits for it.
_busy = threading.Lock()
#: Why the last compilation did not succeed.
_failure: str | None = None


def _marker() -> Path | None:
    """The file that says this installation's loop is compiled. ``None`` without loop or Numba."""
    try:
        spec = importlib.util.find_spec("botlab._runtime._tape_kernel")
        numba = metadata.version("numba")
    except (ImportError, metadata.PackageNotFoundError):
        return None
    if spec is None or spec.origin is None:
        return None
    # Numba drops its cache when a source changes, and keeps one per interpreter and version.
    sources = sorted(Path(spec.origin).parent.glob("_*_kernel.py"))
    stamps = "\0".join(f"{source}\0{source.stat().st_mtime_ns}" for source in sources)
    key = f"{stamps}\0{numba}\0{platform.python_version()}"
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
    global _failure
    with _busy:
        try:
            _failure = _compile(cancelled)
        except (OSError, subprocess.SubprocessError) as exc:
            _failure = str(exc)
        return "omo: the control loop is compiled" if _failure is None else (
            f"omo: the control loop is not compiled: {_failure}")


def _compile(cancelled: threading.Event) -> str | None:
    """``None`` once the loop is compiled, or the reason it is not."""
    marker = _marker()
    if marker is None:
        return "Numba is not installed (pip install numba)"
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
            return (output.strip().splitlines() or [f"exit code {process.returncode}"])[-1][:300]
        marker.parent.mkdir(parents=True, exist_ok=True)
        marker.touch()
    return None


def require() -> None:
    """Refuse a start whose controller would have no compiled loop, and say why."""
    if ready():
        return
    if _busy.locked():
        raise OmoError("the control loop is still being compiled, which can take several minutes; try again later")
    raise OmoError(f"the control loop is not compiled: {_failure or 'restart the OMO service to compile it'}")


def wait(timeout: float) -> None:
    """Let a compilation that is going on finish."""
    if _busy.acquire(timeout=max(0.0, timeout)):
        _busy.release()
