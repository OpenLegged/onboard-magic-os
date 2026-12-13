"""Read-only board probes. Only an observed inactive writer returns status 3.

This script is executed by path with the board's Python, outside the OMO venv.
Only ros-writers requires a sourced ROS environment. It prints a count on success.
"""

from __future__ import annotations

import math
import os
import re
import stat
import subprocess
import sys
import time
from pathlib import Path

ACTIVE, UNKNOWN, INACTIVE = 0, 2, 3
_PROC = Path("/proc")


def _systemd(unit: str) -> int:
    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.@:-]*\.service", unit):
        return UNKNOWN
    output = subprocess.check_output(
        ["/usr/bin/systemctl", "show", "--property=LoadState,ActiveState,MainPID", "--", unit],
        stdin=subprocess.DEVNULL, stderr=subprocess.DEVNULL, text=True, timeout=5,
    )
    lines = output.splitlines()
    if len(lines) != 3:
        return UNKNOWN
    fields = dict(line.split("=", 1) for line in lines)
    if fields["LoadState"] != "loaded" or not fields["MainPID"].isdecimal():
        return UNKNOWN
    pid = int(fields["MainPID"])
    if fields["ActiveState"] == "active" and pid > 0:
        return ACTIVE
    if fields["ActiveState"] == "inactive" and pid == 0:
        return INACTIVE
    return UNKNOWN


def _state_pid(path: Path) -> int | None:
    # The manager records the launcher PID on the fourth line. A missing file
    # is meaningful only inside a readable, searchable state directory.
    if not os.access(path.parent, os.R_OK | os.X_OK):
        raise PermissionError
    if path.name not in os.listdir(path.parent):
        return None
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode) or info.st_size > 4096:
        raise ValueError
    pid = path.read_text(encoding="utf-8").splitlines()[3]
    if not pid.isdecimal() or int(pid) <= 1:
        raise ValueError
    return int(pid)


def _matches(entry: Path, binary: Path) -> bool:
    try:
        target = (entry / "exe").readlink()
    except PermissionError:
        # Linux can hide even a same-user process's executable. Only rule
        # out an unrelated process when neither visible name matches.
        try:
            argv0 = (entry / "cmdline").read_bytes().partition(b"\0")[0]
            comm = (entry / "comm").read_bytes().rstrip(b"\n")
        except FileNotFoundError:
            if entry.exists():
                raise PermissionError from None
            raise
        if (os.path.basename(argv0) == os.fsencode(binary.name)
                or not comm or comm == os.fsencode(binary.name)[:15]):
            raise
        return False
    if str(target) == f"{binary} (deleted)":
        raise ValueError
    return target == binary


def _managed(pid: int, launcher: int) -> bool:
    seen = set()
    while pid > 1 and pid not in seen:
        seen.add(pid)
        fields = (_PROC / str(pid) / "stat").read_bytes().rsplit(b")", 1)[1].split()
        if fields[0] in (b"Z", b"X", b"T", b"t"):
            return False
        if pid == launcher:
            return True
        pid = int(fields[1])
    return False


def _process(state: Path, binary: Path, manager: str) -> int:
    if not state.is_absolute() or not binary.is_absolute() or _systemd(manager) != ACTIVE:
        return UNKNOWN
    binary = binary.resolve(strict=True)
    if not binary.is_file():
        return UNKNOWN
    launcher = _state_pid(state)
    matches = []
    for entry in _PROC.iterdir():
        if entry.name.isdecimal():
            try:
                if _matches(entry, binary):
                    matches.append(int(entry.name))
            except (FileNotFoundError, ProcessLookupError):
                continue  # Process exited or kernel thread with no executable.
    if _state_pid(state) != launcher or _systemd(manager) != ACTIVE:
        return UNKNOWN
    if launcher is None and not matches:
        return INACTIVE
    if launcher is not None and len(matches) == 1 and _managed(matches[0], launcher):
        return ACTIVE
    return UNKNOWN


def _endpoint(peer):
    return (f"{peer.node_namespace.rstrip('/')}/{peer.node_name}", peer.topic_type,
            bytes(peer.endpoint_gid))


def _writers(node, topic: str, subscriber: str, message: str, wait: float) -> int:
    # A cold graph can show zero publishers for seconds. Always observe the
    # entire discovery window, including the presence of the intended receiver.
    start = changed = time.monotonic()
    previous = None
    while True:
        readers = sorted(map(_endpoint, node.get_subscriptions_info_by_topic(topic)))
        writers = sorted(map(_endpoint, node.get_publishers_info_by_topic(topic)))
        now = time.monotonic()
        if previous != (readers, writers):
            changed = now
            previous = readers, writers
        remaining = start + wait - now
        if remaining <= 0:
            if now - changed < 1 or not any(r[:2] == (subscriber, message) for r in readers):
                raise ValueError
            return len(writers)
        time.sleep(min(0.2, remaining))


def _ros_writers(topic: str, subscriber: str, message: str, wait: float) -> int:
    if not math.isfinite(wait) or wait <= 1:
        return UNKNOWN
    if not all(re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", s) for s in (topic, subscriber)):
        return UNKNOWN
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*/msg/[A-Z][A-Za-z0-9_]*", message):
        return UNKNOWN
    import rclpy

    rclpy.init(args=["--ros-args", "--disable-external-lib-logs", "--disable-rosout-logs"])
    try:
        node = rclpy.create_node(f"omo_graph_probe_{os.getpid()}", enable_rosout=False,
                                 start_parameter_services=False)
        try:
            count = _writers(node, topic, subscriber, message, wait)
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
    print(count)
    return 0


def main(argv=None) -> int:
    try:
        match sys.argv[1:] if argv is None else argv:
            case ["systemd", unit]:
                return _systemd(unit)
            case ["process", path, binary, manager]:
                return _process(Path(path), Path(binary), manager)
            case ["ros-writers", topic, subscriber, message, wait]:
                return _ros_writers(topic, subscriber, message, float(wait))
    except Exception:
        # Includes OS errors, malformed status replies and ROS discovery failures.
        return UNKNOWN
    return UNKNOWN


if __name__ == "__main__":
    sys.exit(main())
