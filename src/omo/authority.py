"""Run the approved project lifecycle in order, once per session."""
from __future__ import annotations

import os
import subprocess
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from threading import RLock
from typing import BinaryIO

from ._errors import AuthorityError
from .adapter import CommandStep, DampingStep, Lifecycle


@dataclass(frozen=True)
class CommandResult:
    returncode: int
    stdout: str = ""


Runner = Callable[[Sequence[str], float], CommandResult]


def device_lock() -> BinaryIO:
    """Serialize HIL and real sessions through their last stop step."""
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


def run_command(argv: Sequence[str], timeout: float) -> CommandResult:
    """Run approved argv directly, outside the project and without gateway secrets."""
    env = {key: os.environ[key] for key in (
        "HOME", "USER", "LOGNAME", "LANG", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY",
        "RMW_IMPLEMENTATION", "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE",
    ) if key in os.environ}
    env["PATH"] = "/usr/local/bin:/usr/bin:/bin:/usr/local/sbin:/usr/sbin:/sbin"
    try:
        done = subprocess.run(
            list(argv),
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
    completed: int
    failed: str | None


@dataclass
class Authority:
    """A completed start and the disposition of its one permitted stop."""

    lifecycle: Lifecycle
    started: int
    session: str | None = None
    stop_confirmed: bool = False
    writer_detached: bool = False
    damping_sent: bool = False
    cancelled_before_control: bool = False
    report: ReleaseReport | None = None
    _lock: RLock = field(default_factory=RLock, init=False, repr=False, compare=False)
    _releasing: bool = field(default=False, init=False, repr=False, compare=False)

    def summary(self) -> dict[str, int | str | None]:
        status: dict[str, int | str | None] = {"on_start": self.started}
        if self.report is not None:
            status.update(on_stop=self.report.completed, failed=self.report.failed)
        return status


def _command(step: CommandStep, runner: Runner, timeout: float) -> None:
    try:
        code = runner(step.command, timeout).returncode
    except Exception as exc:
        raise AuthorityError(f"command failed ({type(exc).__name__})") from None
    if type(code) is not int:
        raise AuthorityError("invalid command status")
    if code == 124:
        raise AuthorityError(f"command timed out (exit 124, timeout {timeout:g} s)")
    if code != 0:
        raise AuthorityError(f"command exited with status {code}")


def acquire(
    lifecycle: Lifecycle,
    runner: Runner,
    *,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    check: Callable[[], None] | None = None,
) -> Authority:
    """A failed or cancelled start never grants a session or runs stop actions."""
    for index, step in enumerate(lifecycle.on_start):
        if check is not None:
            check()
        try:
            _command(step, runner, lifecycle.command_timeout_s)
        except AuthorityError as exc:
            raise AuthorityError(f"on_start[{index}]: {exc}") from None
    if check is not None:
        check()
    return Authority(lifecycle=lifecycle, started=len(lifecycle.on_start))


def _stop_step(
    seat: Authority,
    step: CommandStep | DampingStep,
    runner: Runner,
    damping: Callable[[DampingStep], bool] | None,
) -> bool:
    if isinstance(step, CommandStep):
        _command(step, runner, seat.lifecycle.command_timeout_s)
        return True
    if seat.session is not None:
        # The supervisor owns the publisher. Never publish after a confirmed
        # fault stop or if control was never entered.
        return seat.damping_sent
    if damping is None or damping(step) is not True:
        raise AuthorityError("damping was not confirmed")
    seat.damping_sent = True
    return True


def release(
    seat: Authority,
    lifecycle: Lifecycle,
    runner: Runner,
    *,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    damping: Callable[[DampingStep], bool] | None = None,
) -> ReleaseReport:
    """Stop on the first failure. Concurrent callers share the terminal report."""
    with seat._lock:
        if seat.lifecycle != lifecycle:
            raise AuthorityError("Cannot release control with a different lifecycle")
        if seat.report is not None:
            return seat.report
        if seat._releasing:
            raise AuthorityError("Lifecycle stop already in progress")
        if seat.session is not None and not (
            seat.stop_confirmed or seat.damping_sent or seat.cancelled_before_control
            or (seat.writer_detached and lifecycle.damping is None)
        ):
            raise AuthorityError("Cannot release a supervised session before confirmed stop or writer withdrawal")

        seat._releasing = True
        completed = 0
        try:
            for index, step in enumerate(lifecycle.on_stop):
                try:
                    if _stop_step(seat, step, runner, damping):
                        completed += 1
                except BaseException as exc:
                    # An interrupted step may have taken effect. Never replay it.
                    reason = str(exc) if isinstance(exc, AuthorityError) else type(exc).__name__
                    seat.report = ReleaseReport(completed, f"on_stop[{index}]: {reason}")
                    if not isinstance(exc, Exception):
                        raise
                    break
            else:
                seat.report = ReleaseReport(completed, None)
        finally:
            seat._releasing = False
        return seat.report
