"""Control authority: take the single-writer seat, and give it back as found.

The core does not know how a robot grants write access. The adapter declares,
for each other writer of the command entry, how to ask whether it is running
(``active_if``), how to stop it and how to start it, plus one probe that
counts the writers still present on the entry. This module runs that
declaration:

- :func:`acquire` records which declared writers are running and stops those,
  then waits until the probe counts zero. If a stop fails, or the count never
  reaches zero, everything it stopped is started again and it raises. No
  sender may start without a returned :class:`Authority`.
- :func:`release` starts exactly the writers ``acquire`` stopped, and waits
  until each reports running again. A failed start never raises: the report
  names what could not be restored.
- :func:`foreign_writers` is the same probe for the running phase. A sender
  that sees a count above zero is no longer the only writer.

Commands run as argument lists, without shell interpolation, with stdin closed and the
manifest's timeout. The runner is injected so the sequence is testable
without a robot.
"""
from __future__ import annotations

import os
import subprocess
import sys
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import BinaryIO

from ._errors import AuthorityError
from .adapter.manifest import Ownership, Writer


@dataclass(frozen=True)
class CommandResult:
    returncode: int
    stdout: str = ""


# Runs one command under the given timeout in seconds.
Runner = Callable[[Sequence[str], float], CommandResult]


def device_lock() -> BinaryIO:
    """Serialize HIL and real handoffs, including rollback, across this board account."""
    import fcntl

    folder = Path.home() / ".omo"
    folder.mkdir(mode=0o700, exist_ok=True)
    handle = (folder / "ownership.lock").open("ab")
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        handle.close()
        raise AuthorityError("Cannot lock control authority. Check for another OMO session.") from exc
    return handle


def _command(argv: Sequence[str]) -> list[str]:
    if argv[0] != "omo-probe":
        return list(argv)
    script = str(Path(__file__).with_name("ownership_probe.py"))
    if len(argv) >= 2 and argv[1] == "ros-writers":
        if len(argv) != 7 or not Path(argv[2]).is_absolute():
            raise ValueError("expected an absolute ROS setup path, topic, subscriber, message type and wait")
        # Use the board's ROS Python. The approved setup path is a positional
        # argument to fixed code, never interpolated into shell syntax.
        return ["/bin/bash", "--noprofile", "--norc", "-c",
                'source "$1" >/dev/null && shift && exec /usr/bin/python3 -B "$@"',
                "omo-probe", argv[2], script, argv[1], *argv[3:]]
    return [sys.executable, "-I", "-B", script, *argv[1:]]


def run_command(argv: Sequence[str], timeout: float) -> CommandResult:
    """Run an approved argument list outside the project and without gateway secrets."""
    env = {key: os.environ[key] for key in (
        "HOME", "USER", "LOGNAME", "LANG", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY",
        "RMW_IMPLEMENTATION", "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE",
    ) if key in os.environ}
    env["PATH"] = "/usr/local/bin:/usr/bin:/bin:/usr/local/sbin:/usr/sbin:/sbin"
    try:
        done = subprocess.run(
            _command(argv),
            cwd="/",
            env=env,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            errors="replace",
            timeout=timeout,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return CommandResult(124)
    except (OSError, ValueError, OverflowError):
        return CommandResult(127)
    return CommandResult(done.returncode, done.stdout)


@dataclass(frozen=True)
class ReleaseReport:
    restored: tuple[str, ...]
    failed: tuple[str, ...]


@dataclass
class Authority:
    """What acquire stopped on the way in; release starts exactly these again."""

    stopped: tuple[str, ...]
    report: ReleaseReport | None = None
    ownership: Ownership | None = None
    session: str | None = None
    stop_confirmed: bool = False


def acquire(
    ownership: Ownership,
    runner: Runner,
    *,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    check: Callable[[], None] | None = None,
) -> Authority:
    """Stop the other writers and prove the command entry is clear."""
    stopped: list[str] = []
    try:
        active = [w for w in ownership.writers if _is_running(w, ownership, runner)]
        for writer in active:
            if check is not None:
                check()
            # Include this writer in rollback if the command or its status
            # check is interrupted. _restore only starts a proven inactive one.
            stopped.append(writer.id)
            code = runner(writer.stop, ownership.command_timeout_s).returncode
            # A successful management command may be a no-op. Conversely a
            # timed-out command may already have stopped the writer.
            if not _wait_state(writer, ownership, runner, clock, sleep, running=False,
                               timeout_s=ownership.acquire.settle_timeout_s if code in (0, 124) else 0):
                stopped.pop()
                if code == 0:
                    raise AuthorityError(f"Writer {writer.id!r} is still running after stop")
            if code != 0:
                raise AuthorityError(f"Could not stop writer {writer.id!r} (exit {code})")
        if check is not None:
            check()
        remaining = _poll(ownership, runner, clock, sleep, ownership.acquire.settle_timeout_s)
        if remaining:
            raise AuthorityError(
                f"{remaining} writer(s) still on the command entry after "
                f"{ownership.acquire.settle_timeout_s:g} s; not taking control"
            )
    except BaseException as exc:
        report = _restore(ownership, runner, stopped, clock, sleep)
        if not isinstance(exc, Exception) and not report.failed:
            raise
        raise AuthorityError(
            f"{exc}; started again: {_names(report.restored)}, "
            f"not restored: {_names(report.failed)}"
        ) from None
    return Authority(stopped=tuple(stopped), ownership=ownership)


def release(
    authority: Authority,
    ownership: Ownership,
    runner: Runner,
    *,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> ReleaseReport:
    """Start again what acquire stopped. A second call returns the first report."""
    if authority.ownership is not None and authority.ownership != ownership:
        raise AuthorityError("Cannot restore control with a different ownership profile")
    if authority.session is not None and not authority.stop_confirmed:
        raise AuthorityError("Cannot release a supervised session before confirmed stop")
    if authority.report is None:
        authority.report = _restore(ownership, runner, authority.stopped, clock, sleep)
    return authority.report


def foreign_writers(ownership: Ownership, runner: Runner) -> int:
    """Number of other writers the adapter's probe counts on the command entry."""
    result = runner(ownership.acquire.probe, ownership.command_timeout_s)
    if result.returncode != 0:
        raise AuthorityError(f"Writer probe failed (exit {result.returncode})")
    output = result.stdout.strip()
    try:
        count = int(output)
    except ValueError:
        count = -1
    if count < 0:
        raise AuthorityError(f"Writer probe printed {output!r}, expected a count")
    return count


def _is_running(writer: Writer, ownership: Ownership, runner: Runner) -> bool:
    # The profile's status probe must normalize inactive to 3 (as in the
    # systemd is-active contract). A failed probe is never evidence of absence.
    code = runner(writer.active_if, ownership.command_timeout_s).returncode
    if code not in (0, 3):
        raise AuthorityError(f"Unknown state for writer {writer.id!r} (exit {code})")
    return code == 0


def _poll(
    ownership: Ownership,
    runner: Runner,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    timeout_s: float,
) -> int:
    """Ask the probe until it counts zero; the last count if the time runs out."""
    deadline = clock() + timeout_s
    while True:
        count = foreign_writers(ownership, runner)
        if count == 0:
            return 0
        remaining_time = deadline - clock()
        if remaining_time <= 0:
            return count
        sleep(min(ownership.poll_interval_s, remaining_time))


def _restore(
    ownership: Ownership,
    runner: Runner,
    stopped: Sequence[str],
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> ReleaseReport:
    """Start the given writers again, last stopped first, and confirm each one."""
    writers = {writer.id: writer for writer in ownership.writers}
    restored: list[str] = []
    failed: list[str] = []
    for writer_id in reversed(stopped):
        writer = writers.get(writer_id)
        if writer is None:
            failed.append(writer_id)
            continue
        try:
            running = _is_running(writer, ownership, runner)
            if not running:
                started = runner(writer.start, ownership.command_timeout_s).returncode == 0
                running = started and _wait_state(writer, ownership, runner, clock, sleep,
                                                  running=True, timeout_s=ownership.release.timeout_s)
        except Exception:
            # Unknown is a failed restoration. Continue restoring other writers.
            running = False
        (restored if running else failed).append(writer_id)
    # A later controller's start sequence can stop a service restored earlier.
    # Report the final state, without repeatedly trying to start competing writers.
    for writer_id in restored.copy():
        if writer_id == stopped[0]:
            continue
        try:
            if _is_running(writers[writer_id], ownership, runner):
                continue
        except Exception:
            pass
        restored.remove(writer_id)
        failed.append(writer_id)
    return ReleaseReport(restored=tuple(restored), failed=tuple(failed))


def _wait_state(
    writer: Writer,
    ownership: Ownership,
    runner: Runner,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    *,
    running: bool,
    timeout_s: float,
) -> bool:
    """Allow an in-progress start/stop to settle, never accept unknown as inactive."""
    deadline = clock() + timeout_s
    while True:
        try:
            if _is_running(writer, ownership, runner) == running:
                return True
        except AuthorityError:
            if clock() >= deadline:
                raise
        remaining_time = deadline - clock()
        if remaining_time <= 0:
            return False
        sleep(min(ownership.poll_interval_s, remaining_time))


def _names(items: Sequence[str]) -> str:
    return ", ".join(items) or "none"
