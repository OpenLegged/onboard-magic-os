"""Lifecycle execution with inert commands and a simulated board."""
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from threading import Event

import pytest

from omo._errors import AuthorityError
from omo.adapter import DampingStep, Lifecycle
from omo.adapter.manifest import _validate_profile
from omo.authority import CommandResult, ReleaseReport, acquire, release, run_command
from tests.omo.conftest import complete_document

BOTH = ("mc", "policy_runtime")
START = [("down", name) for name in BOTH]
STOP = [("up", name) for name in reversed(BOTH)]
DAMPING = DampingStep("damping", 0.5, 0.2)


class Clock:
    """A clock that only moves when someone sleeps."""

    def __init__(self):
        self.now = 0.0
        self.sleeps = []

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        self.now += seconds


class Board:
    def __init__(self, running=()):
        self.running = set(running)
        self.calls = []
        self.timeouts = []
        self.fail = {}

    def runner(self, argv, timeout):
        argv = tuple(argv)
        self.calls.append(argv)
        self.timeouts.append(timeout)
        if argv in self.fail:
            return CommandResult(self.fail[argv])
        verb, name = argv
        if verb == "down":
            self.running.discard(name)
        elif verb == "up":
            self.running.add(name)
        else:
            raise AssertionError(f"unexpected command {argv}")
        return CommandResult(0)


def take(board: Board, declared: Lifecycle, clock: Clock, **kwargs):
    return acquire(declared, board.runner, clock=clock, sleep=clock.sleep, **kwargs)


def give_back(board: Board, declared: Lifecycle, authority, clock: Clock, **kwargs):
    return release(authority, declared, board.runner, clock=clock, sleep=clock.sleep, **kwargs)


@pytest.fixture
def plan():
    return _validate_profile(complete_document()).lifecycle


@pytest.fixture
def damped(plan):
    return replace(plan, on_stop=(DAMPING, plan.on_stop[0]))


@pytest.mark.parametrize("running", [(), BOTH[:1], BOTH])
def test_order_is_independent_of_initial_state(plan, running):
    clock, board = Clock(), Board(running)
    seat = take(board, plan, clock)
    assert board.calls == START and not board.running
    assert seat.summary() == {"on_start": 2}
    assert give_back(board, plan, seat, clock) == ReleaseReport(2, None)
    assert seat.summary() == {"on_start": 2, "on_stop": 2, "failed": None}
    assert board.calls == START + STOP and board.running == set(BOTH)
    assert board.timeouts == [2.0] * 4 and not clock.sleeps


def test_empty_start_and_stop_are_independent(plan):
    board = Board()
    for start, stop in [((), plan.on_stop), (plan.on_start, ())]:
        chosen = replace(plan, on_start=start, on_stop=stop)
        seat = acquire(chosen, board.runner)
        assert release(seat, chosen, board.runner) == ReleaseReport(len(stop), None)
    assert board.calls == STOP + START


@pytest.mark.parametrize("index, status", [(0, 1), (1, 124), (1, -9), (0, False)])
def test_start_failure_does_not_run_any_stop_commands(plan, index, status):
    board = Board(BOTH)
    board.fail[START[index]] = status
    with pytest.raises(AuthorityError, match=rf"on_start\[{index}\]"):
        acquire(plan, board.runner)
    assert board.calls == START[:index+1]


@pytest.mark.parametrize("cancel_after", [0, 1, 2])
def test_connection_checked_between_steps_and_before_grant(plan, cancel_after):
    board = Board()

    def check():
        if len(board.calls) == cancel_after:
            raise AuthorityError("disconnected")

    with pytest.raises(AuthorityError, match="disconnected"):
        acquire(plan, board.runner, check=check)
    assert board.calls == START[:cancel_after]


def test_runner_errors_fail_closed_and_do_not_disclose_command_data(plan):
    def broken(argv, timeout):
        raise OSError("sensitive command data")

    with pytest.raises(AuthorityError, match="OSError") as caught:
        acquire(plan, broken)
    assert "sensitive" not in str(caught.value)
    seat = acquire(plan, Board().runner)
    report = release(seat, plan, broken)
    assert report.completed == 0 and "OSError" in report.failed and "sensitive" not in report.failed


@pytest.mark.parametrize("index, status", [(0, 1), (0, 124), (1, 127)])
def test_failed_stop_never_advances_or_retries(plan, index, status):
    board = Board()
    seat = acquire(plan, board.runner)
    board.fail[STOP[index]] = status
    report = release(seat, plan, board.runner)
    assert report.completed == index and f"on_stop[{index}]" in report.failed
    assert str(status) in report.failed
    assert release(seat, plan, board.runner) is report
    assert board.calls == START + STOP[:index+1]


def test_stop_must_match_original_plan(plan):
    board = Board()
    seat = acquire(plan, board.runner)
    with pytest.raises(AuthorityError, match="different lifecycle"):
        release(seat, replace(plan, on_stop=plan.on_stop[::-1]), board.runner)
    assert board.calls == START and seat.report is None


@pytest.mark.parametrize("damping", [None, lambda _: False, lambda _: 1, lambda _: None])
def test_missing_or_inconclusive_damping_blocks_the_next_step(damped, damping):
    board = Board()
    seat = acquire(damped, board.runner)
    report = release(seat, damped, board.runner, damping=damping)
    assert report.completed == 0 and "damping" in report.failed
    assert release(seat, damped, board.runner, damping=lambda _: True) is report
    assert board.calls == START and not seat.damping_sent


def test_concurrent_callers_wait_for_one_damping_and_one_stop(damped):
    board, entered, resume = Board(), Event(), Event()
    seat = acquire(damped, board.runner)
    calls = []

    def damping(step):
        calls.append(step)
        entered.set()
        return resume.wait(timeout=3)

    with ThreadPoolExecutor(2) as pool:
        first = pool.submit(release, seat, damped, board.runner, damping=damping)
        assert entered.wait(timeout=3) and board.calls == START
        second = pool.submit(release, seat, damped, board.runner, damping=damping)
        resume.set()
        assert first.result() is second.result()
        assert first.result() == ReleaseReport(2, None)
    assert calls == [DAMPING] and seat.damping_sent
    assert board.calls == START + STOP[:1]


def test_interrupted_stop_cannot_be_replayed(damped):
    board = Board()
    seat = acquire(damped, board.runner)

    def interrupted(argv, timeout):
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        release(seat, damped, interrupted, damping=lambda _: True)
    report = release(seat, damped, board.runner)
    assert report.completed == 1 and "KeyboardInterrupt" in report.failed
    assert board.calls == START


@pytest.mark.parametrize("flag, completed", [
    ("damping_sent", 2), ("stop_confirmed", 1), ("cancelled_before_control", 1),
])
def test_supervised_session_requires_handoff_and_never_publishes_from_release(damped, flag, completed):
    board = Board()
    seat = acquire(damped, board.runner)
    seat.session = "supervised"
    with pytest.raises(AuthorityError, match="before confirmed stop"):
        release(seat, damped, board.runner, damping=lambda _: True)
    assert seat.report is None and board.calls == START
    setattr(seat, flag, True)
    report = release(seat, damped, board.runner, damping=lambda _: pytest.fail("double publication"))
    assert report == ReleaseReport(completed, None)
    assert board.calls == START + STOP[:1]


def test_run_command_uses_literal_arguments_and_a_clean_environment(monkeypatch):
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", "test-token")
    python = [sys.executable, "-I", "-c"]
    probe = "import os, sys; print(sys.argv[1], os.getcwd(), os.getenv('BOTLAB_HIL_GATEWAY_TOKEN'), repr(sys.stdin.read()))"
    assert run_command([*python, probe, "$HOME; *"], 5) == CommandResult(0, "$HOME; * / None ''\n")
    assert run_command(["omo-no-such-command"], 5).returncode == 127
    assert run_command([*python, "import time; time.sleep(5)"], 0.2).returncode == 124
