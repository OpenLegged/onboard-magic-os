"""Linux controller placement, within the CPUs allowed at service startup."""

from __future__ import annotations

import os
import sys
from contextlib import contextmanager, suppress
from pathlib import Path


def cpu_clusters() -> dict[str, set[int]]:
    """Keep the existing tolerance for near-equal small cores."""
    if sys.platform != "linux" or not hasattr(os, "sched_setaffinity"):
        return {}
    try:
        allowed = os.sched_getaffinity(0)
        capacity = {
            n: int(Path(f"/sys/devices/system/cpu/cpu{n}/cpu_capacity").read_text())
            for n in allowed
        }
        least = min(capacity.values())
    except (AttributeError, OSError, ValueError):
        return {}
    little = {n for n, value in capacity.items() if value * 3 <= least * 4}
    if least <= 0 or little == allowed:
        return {}
    return {"little": little, "big": allowed - little}


def controller_cpus(preference: str, clusters: dict[str, set[int]] | None = None) -> tuple[list[int], str | None]:
    """Resolve one launch. An empty snapshot must never trigger a broader probe."""
    if preference == "auto":
        return [], None
    if clusters is None:
        clusters = cpu_clusters()
    cpus = sorted(clusters.get(preference, ()))
    detail = f"CPUs {cpus}" if cpus else "no distinct CPU clusters available, inheriting affinity"
    return cpus, f"omo-affinity: {preference} requested, {detail}"


@contextmanager
def placement(cpus):
    """Temporarily pin the calling thread and any threads it starts."""
    previous = None
    if cpus:
        try:
            allowed = os.sched_getaffinity(0)
            os.sched_setaffinity(0, cpus)
            previous = allowed
        except OSError as exc:
            print(f"omo-affinity: inheriting affinity ({exc})", file=sys.stderr)
    try:
        yield
    finally:
        if previous is not None:
            with suppress(OSError):
                os.sched_setaffinity(0, previous)


@contextmanager
def hil_cpus():
    """Remember eligible CPUs before the service defaults to the small cores."""
    clusters = cpu_clusters()
    little = clusters.get("little", set())
    with placement(little if len(little) >= 2 else None):
        yield clusters


# Apply the mask in the child before any runtime or native thread pools load.
# Avoid preexec_fn in the multithreaded gateway and never rebind the ROS sender.
_BIND = (
    "import os, sys\n"
    "os.sched_setaffinity(0, {int(n) for n in sys.argv[1].split(',')})\n"
    "os.execvp(sys.argv[2], sys.argv[2:])\n"
)


def controller_command(command: list[str], cpus: list[int] | None) -> list[str]:
    if not cpus:
        return command
    return [sys.executable, "-S", "-c", _BIND, ",".join(map(str, cpus)), *command]
