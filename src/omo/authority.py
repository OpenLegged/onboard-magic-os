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

Commands run as argument lists, without a shell, with stdin closed and the
manifest's timeout. The runner is injected so the sequence is testable
without a robot.
"""
from __future__ import annotations

import subprocess
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass

from ._errors import AuthorityError
from .adapter.manifest import Ownership, Writer


@dataclass(frozen=True)
class CommandResult:
    returncode: int
    stdout: str = ""


# Runs one command under the given timeout in seconds.
Runner = Callable[[Sequence[str], float], CommandResult]


def run_command(argv: Sequence[str], timeout: float) -> CommandResult:
    """Run a command without a shell. A command that cannot run exits non-zero."""
    try:
        done = subprocess.run(
            list(argv),
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return CommandResult(124)
    except OSError:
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
) -> Authority:
    """Stop the other writers and prove the command entry is clear."""
    stopped: list[str] = []
    try:
        for writer in ownership.writers:
            if not _is_running(writer, ownership, runner):
                continue
            code = runner(writer.stop, ownership.command_timeout_s).returncode
            if code != 0:
                raise AuthorityError(f"Could not stop writer {writer.id!r} (exit {code})")
            stopped.append(writer.id)
        remaining = _poll(ownership, runner, clock, sleep, ownership.acquire.settle_timeout_s)
        if remaining:
            raise AuthorityError(
                f"{remaining} writer(s) still on the command entry after "
                f"{ownership.acquire.settle_timeout_s:g} s; not taking control"
            )
    except AuthorityError as exc:
        report = _restore(ownership, runner, stopped, clock, sleep)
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
        started = runner(writer.start, ownership.command_timeout_s).returncode == 0
        try:
            running = started and _wait_running(writer, ownership, runner, clock, sleep)
        except AuthorityError:
            # Unknown is a failed restoration. Continue restoring other writers.
            running = False
        (restored if running else failed).append(writer_id)
    return ReleaseReport(restored=tuple(restored), failed=tuple(failed))


def _wait_running(
    writer: Writer,
    ownership: Ownership,
    runner: Runner,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> bool:
    """True as soon as the writer reports running, False when the time runs out."""
    deadline = clock() + ownership.release.timeout_s
    while True:
        if _is_running(writer, ownership, runner):
            return True
        remaining_time = deadline - clock()
        if remaining_time <= 0:
            return False
        sleep(min(ownership.poll_interval_s, remaining_time))


def _names(items: Sequence[str]) -> str:
    return ", ".join(items) or "none"
