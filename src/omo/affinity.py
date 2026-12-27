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
    """Resolve one launch. An empty snapshot must never trigger a broader probe.

    ``auto`` prefers the big cores: where the topology tells them apart, the controller
    is placed on them from the start, inference and numeric-library threads included;
    where it does not, the controller keeps the CPUs it inherited."""
    if clusters is None:
        clusters = cpu_clusters()
    cpus = sorted(clusters.get("big" if preference == "auto" else preference, ()))
    detail = f"{'big ' if preference == 'auto' else ''}CPUs {cpus}" if cpus else (
        "no distinct CPU clusters available, inheriting affinity")
    return cpus, f"omo-affinity: {preference} requested, {detail}"


def loading_cpus(clusters: dict[str, set[int]] | None) -> list[int]:
    """Every CPU the service was allowed when it started — where a controller that chose no
    CPUs of its own does its one-time loading. ``[]`` where the topology is unknown."""
    if not clusters:
        return []
    return sorted(set().union(*clusters.values()))


@contextmanager
def placement(cpus):
    """Temporarily pin the calling thread and any threads it starts."""
    previous = None
    if cpus and hasattr(os, "sched_getaffinity") and hasattr(os, "sched_setaffinity"):
        try:
            allowed = os.sched_getaffinity(0)
            os.sched_setaffinity(0, cpus)
            previous = allowed
            given = os.sched_getaffinity(0)
            if set(cpus) - given:  # a cpuset kept some of them
                print(f"omo-affinity: on the allowed CPUs {sorted(given)}, not all of {sorted(cpus)}",
                      file=sys.stderr)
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
# ``auto`` only prefers its CPUs. Where a cpuset or mask keeps the child from them it goes on
# with what it inherited — saying so first, its stderr being the run's log — instead of failing.
_PREFER = (
    "import os, sys\n"
    "wanted = {int(n) for n in sys.argv[1].split(',')}\n"
    "inherited = sorted(os.sched_getaffinity(0))\n"
    "note = ''\n"
    "try:\n"
    "    os.sched_setaffinity(0, wanted)\n"
    "    given = sorted(os.sched_getaffinity(0))\n"
    "    if set(given) != wanted:\n"
    "        note = 'on the allowed CPUs %s, not all of the big CPUs %s' % (given, sorted(wanted))\n"
    "except OSError as exc:\n"
    "    note = 'on the inherited CPUs %s: the big CPUs %s are not allowed (%s)' % ("
    "inherited, sorted(wanted), exc)\n"
    "if note:\n"
    "    print('omo-affinity: auto, ' + note, file=sys.stderr, flush=True)\n"
    "os.execvp(sys.argv[2], sys.argv[2:])\n"
)


def controller_command(command: list[str], cpus: list[int] | None,
                       clusters: dict[str, set[int]] | None = None, *, prefer: bool = False) -> list[str]:
    """The controller's command, placed. A project that chose CPUs has it pinned there before it
    execs. One that did not inherits the service's mask — and where the service knows a wider set
    than that, the controller is told to load there (``--load-cpus``) and goes back to what it
    inherited before its first control period (:class:`Loading`). ``prefer``: the CPUs are what
    ``auto`` found, not a project's choice — kept where allowed, and said over where not."""
    if not hasattr(os, "sched_getaffinity"):
        return command
    if cpus:
        return [sys.executable, "-S", "-c", _PREFER if prefer else _BIND,
                ",".join(map(str, cpus)), *command]
    load = loading_cpus(clusters)
    if load and set(load) - os.sched_getaffinity(0):  # CPUs the child would not inherit
        return [*command, "--load-cpus", ",".join(map(str, load))]
    return command


class Loading:
    """A controller's one-time work — imports, the model, the control graph, its sessions — on
    every CPU it is allowed to load on, then its control on the CPUs it started with. The paired
    service names the loading CPUs; the mask in effect when the controller starts is the one every
    thread of it goes back to. Where a mask cannot be set the run goes on as it would have, and
    the run's log says so."""

    def __init__(self, cpus: str) -> None:
        self.control = frozenset(os.sched_getaffinity(0))
        self.load = frozenset(int(n) for n in cpus.split(","))
        try:
            os.sched_setaffinity(0, self.load)
        except OSError as exc:
            self.load = self.control
            print(f"omo-affinity: loading on the inherited CPUs ({exc})", file=sys.stderr)

    def control_again(self) -> None:
        """Before the first control period: the whole process back on the CPUs it started with."""
        if self.load == self.control:
            return
        try:
            os.sched_setaffinity(0, self.control)
            # Threads a loaded runtime started in between keep the mask they were started with.
            for thread in Path("/proc/self/task").iterdir():
                tid = int(thread.name)
                if os.sched_getaffinity(tid) != self.control:
                    with suppress(ProcessLookupError):  # gone meanwhile
                        os.sched_setaffinity(tid, self.control)
        except OSError as exc:
            print(f"omo-affinity: not back on the inherited CPUs ({exc})", file=sys.stderr)
            return
        print(f"omo-affinity: auto, loaded on CPUs {sorted(self.load)}, "
              f"controlling on the inherited CPUs {sorted(self.control)}", file=sys.stderr)
