"""Control authority: stop the others and prove the entry is clear, or put everything back."""
import sys

import pytest

from omo._errors import AuthorityError
from omo.adapter.manifest import Acquire, Ownership, Release, Writer, validate_manifest
from omo.authority import CommandResult, acquire, foreign_writers, release, run_command
from tests.omo.conftest import complete_document

BOTH = ("vendor_controller", "policy_runtime")
RESTORE = (
    ("running", "policy_runtime"),
    ("start", "policy_runtime"),
    ("running", "policy_runtime"),
    ("running", "vendor_controller"),
    ("start", "vendor_controller"),
    ("running", "vendor_controller"),
    ("running", "policy_runtime"),
)


def ownership(*writer_ids: str) -> Ownership:
    return Ownership(
        command_timeout_s=10.0,
        poll_interval_s=0.2,
        acquire=Acquire(probe=("count",), settle_timeout_s=5.0),
        release=Release(timeout_s=10.0),
        writers=tuple(
            Writer(writer_id, ("running", writer_id), ("stop", writer_id), ("start", writer_id))
            for writer_id in writer_ids
        ),
        resources=(),
    )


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
    """Answers the commands of the fictional adapter: running / stop / start / count."""

    def __init__(self, running=(), foreign=0, probe=None):
        self.running = set(running)
        self.foreign = foreign  # a count, or the counts the probe gives one ask at a time
        self.probe = probe  # a fixed probe answer that replaces the count
        self.calls = []
        self.fail = {}  # command -> exit status
        self.never_running = set()  # writers that report stopped however often they are asked
        self.late = set()  # writers that report running only from the second ask after a start
        self.hold_one_answer = set()

    def runner(self, argv, timeout):
        argv = tuple(argv)
        self.calls.append(argv)
        if argv in self.fail:
            return CommandResult(self.fail[argv])
        verb, *rest = argv
        if verb == "running":
            if rest[0] in self.hold_one_answer:
                self.hold_one_answer.discard(rest[0])
                return CommandResult(3)
            return CommandResult(0 if rest[0] in self.running - self.never_running else 3)
        if verb == "stop":
            self.running.discard(rest[0])
            return CommandResult(0)
        if verb == "start":
            self.running.add(rest[0])
            if rest[0] in self.late:
                self.hold_one_answer.add(rest[0])
            return CommandResult(0)
        if verb == "count":
            return self.probe or CommandResult(0, f"{self.next_count()}\n")
        raise AssertionError(f"unexpected command {argv}")

    def next_count(self) -> int:
        if isinstance(self.foreign, list):
            return self.foreign.pop(0) if len(self.foreign) > 1 else self.foreign[0]
        return self.foreign


def take(board: Board, declared: Ownership, clock: Clock):
    return acquire(declared, board.runner, clock=clock, sleep=clock.sleep)


def give_back(board: Board, declared: Ownership, authority, clock: Clock):
    return release(authority, declared, board.runner, clock=clock, sleep=clock.sleep)


def test_the_typed_manifest_drives_the_sequence():
    board = Board(running=BOTH)
    declared = validate_manifest(complete_document()).ownership
    authority = take(board, declared, Clock())
    assert authority.stopped == BOTH
    assert give_back(board, declared, authority, Clock()).restored == BOTH[::-1]


def test_acquire_stops_the_running_writers_and_waits_until_the_entry_is_clear():
    board = Board(running=BOTH, foreign=[1, 0])
    clock = Clock()
    authority = take(board, ownership(*BOTH), clock)
    assert authority.stopped == BOTH
    assert board.calls == [
        ("running", "vendor_controller"),
        ("running", "policy_runtime"),
        ("stop", "vendor_controller"),
        ("running", "vendor_controller"),
        ("stop", "policy_runtime"),
        ("running", "policy_runtime"),
        ("count",),
        ("count",),
    ]
    assert clock.sleeps == [0.2]


def test_acquire_leaves_a_writer_that_was_not_running_alone():
    board = Board(running={"policy_runtime"})
    authority = take(board, ownership(*BOTH), Clock())
    assert authority.stopped == ("policy_runtime",)
    assert ("stop", "vendor_controller") not in board.calls
    assert board.running == set()


def test_acquire_refuses_while_a_writer_stays_and_restores_what_it_stopped():
    board = Board(running=BOTH, foreign=1)
    clock = Clock()
    with pytest.raises(AuthorityError, match=(
        r"1 writer\(s\) still on the command entry after 5 s; not taking control; "
        r"started again: policy_runtime, vendor_controller, not restored: none"
    )):
        take(board, ownership(*BOTH), clock)
    assert board.running == set(BOTH)
    assert sum(clock.sleeps) == pytest.approx(5.0)
    assert board.calls[-len(RESTORE):] == list(RESTORE)


def test_acquire_rolls_back_when_a_stop_fails():
    board = Board(running=BOTH)
    board.fail[("stop", "policy_runtime")] = 1
    with pytest.raises(AuthorityError, match=(
        r"Could not stop writer 'policy_runtime' \(exit 1\); "
        r"started again: vendor_controller, not restored: none"
    )):
        take(board, ownership(*BOTH), Clock())
    # The writer that would not stop is still running; the other one is back.
    assert board.running == set(BOTH)
    assert ("count",) not in board.calls


@pytest.mark.parametrize("probe", [
    CommandResult(2), CommandResult(0, "many\n"), CommandResult(0, "-1\n"),
])
def test_acquire_rolls_back_when_the_probe_cannot_be_trusted(probe):
    board = Board(running={"policy_runtime"}, probe=probe)
    with pytest.raises(AuthorityError, match="Writer probe"):
        take(board, ownership(*BOTH), Clock())
    assert board.running == {"policy_runtime"}


def test_foreign_writers_is_the_probe_for_the_running_phase():
    board = Board(foreign=2)
    assert foreign_writers(ownership(), board.runner) == 2
    assert board.calls == [("count",)]


def test_release_starts_exactly_what_acquire_stopped_and_confirms_each():
    board = Board(running=BOTH)
    clock = Clock()
    authority = take(board, ownership(*BOTH), clock)
    board.calls.clear()
    report = give_back(board, ownership(*BOTH), authority, clock)
    assert report.restored == ("policy_runtime", "vendor_controller")
    assert report.failed == ()
    assert board.calls == list(RESTORE)
    assert board.running == set(BOTH)


def test_release_waits_for_a_writer_that_reports_running_late():
    board = Board(running={"policy_runtime"})
    board.late.add("policy_runtime")
    clock = Clock()
    authority = take(board, ownership(*BOTH), clock)
    board.calls.clear()
    report = give_back(board, ownership(*BOTH), authority, clock)
    assert report.restored == ("policy_runtime",)
    assert board.calls == [
        ("running", "policy_runtime"),
        ("start", "policy_runtime"),
        ("running", "policy_runtime"),
        ("running", "policy_runtime"),
    ]
    assert clock.sleeps[-1] == 0.2


def test_release_happens_once():
    board = Board(running={"policy_runtime"})
    clock = Clock()
    authority = take(board, ownership(*BOTH), clock)
    first = give_back(board, ownership(*BOTH), authority, clock)
    board.calls.clear()
    assert give_back(board, ownership(*BOTH), authority, clock) is first
    assert board.calls == []


def test_release_reports_what_it_could_not_restore():
    board = Board(running=BOTH)
    clock = Clock()
    authority = take(board, ownership(*BOTH), clock)
    board.fail[("start", "vendor_controller")] = 1
    board.never_running.add("policy_runtime")
    report = give_back(board, ownership(*BOTH), authority, clock)
    assert report.restored == ()
    assert report.failed == ("policy_runtime", "vendor_controller")
    assert board.running == {"policy_runtime"}
    assert sum(clock.sleeps) == pytest.approx(10.0)


def test_release_after_an_empty_acquire_runs_nothing():
    board = Board()
    authority = take(board, ownership(), Clock())
    board.calls.clear()
    report = give_back(board, ownership(), authority, Clock())
    assert report.restored == report.failed == ()
    assert board.calls == []


def test_run_command_runs_without_a_shell_and_times_out():
    python = [sys.executable, "-c"]
    assert run_command([*python, "print(2)"], 5) == CommandResult(0, "2\n")
    assert run_command([*python, "print('$HOME')"], 5).stdout == "$HOME\n"
    assert run_command([*python, "import sys; print(sys.stdin.read())"], 5).stdout == "\n"
    assert run_command(["omo-no-such-command"], 5).returncode == 127
    assert run_command([*python, "import time; time.sleep(5)"], 0.2).returncode == 124


@pytest.mark.parametrize("code", [1, 2, 4, 124, 127, -9])
def test_unreadable_active_check_prevents_takeover_and_restores_prior_writers(code):
    board = Board(running=BOTH)
    board.fail[("running", "policy_runtime")] = code
    with pytest.raises(AuthorityError, match="Unknown state"):
        take(board, ownership(*BOTH), Clock())
    assert board.running == set(BOTH)
    assert ("count",) not in board.calls
    assert not any(call[0] == "stop" for call in board.calls)


def test_unknown_state_during_restoration_is_recorded_and_does_not_block_other_writers():
    board = Board(running=BOTH)
    declared = ownership(*BOTH)
    seat = take(board, declared, Clock())
    board.fail[("running", "policy_runtime")] = 124
    report = give_back(board, declared, seat, Clock())
    assert report.restored == ("vendor_controller",)
    assert report.failed == ("policy_runtime",)


def test_mismatched_ownership_cannot_restore_other_commands():
    board = Board(running=BOTH)
    seat = take(board, ownership(*BOTH), Clock())
    with pytest.raises(AuthorityError, match="different ownership"):
        give_back(board, ownership(), seat, Clock())
    assert not board.running


def test_a_successful_stop_that_does_nothing_prevents_takeover():
    board = Board(running=BOTH)
    board.fail["stop", BOTH[1]] = 0
    clock = Clock()
    with pytest.raises(AuthorityError, match="still running after stop"):
        take(board, ownership(*BOTH), clock)
    assert board.running == set(BOTH)
    assert ("start", BOTH[1]) not in board.calls and ("count",) not in board.calls
    assert clock.now == pytest.approx(5)


def test_stop_timeout_that_did_stop_is_rolled_back():
    board = Board(running=BOTH)

    def runner(argv, timeout):
        result = board.runner(argv, timeout)
        return CommandResult(124) if argv == ("stop", BOTH[1]) else result

    with pytest.raises(AuthorityError, match="exit 124"):
        acquire(ownership(*BOTH), runner)
    assert board.running == set(BOTH)


def test_stop_and_start_wait_for_in_progress_state():
    board = Board(running=[BOTH[0]])
    clock = Clock()
    transitioning = False

    def runner(argv, timeout):
        nonlocal transitioning
        if transitioning and argv[0] == "running":
            transitioning = False
            return CommandResult(2)
        transitioning = argv[0] in ("start", "stop")
        return board.runner(argv, timeout)

    declared = ownership(*BOTH)
    seat = acquire(declared, runner, clock=clock, sleep=clock.sleep)
    assert seat.stopped == BOTH[:1]
    assert release(seat, declared, runner, clock=clock, sleep=clock.sleep).restored == BOTH[:1]
    assert clock.sleeps == [0.2, 0.2]


def test_recovery_never_starts_a_controller_that_is_back_already():
    board = Board(running=BOTH)
    declared = ownership(*BOTH)
    seat = take(board, declared, Clock())
    board.running.add(BOTH[0])
    assert give_back(board, declared, seat, Clock()).restored == BOTH[::-1]
    assert ("start", BOTH[0]) not in board.calls


def test_controller_starting_last_can_displace_an_earlier_writer():
    board = Board(running=BOTH)
    declared = ownership(*BOTH)
    seat = take(board, declared, Clock())

    def runner(argv, timeout):
        if argv == ("start", BOTH[0]):
            board.running.discard(BOTH[1])
        return board.runner(argv, timeout)

    report = release(seat, declared, runner)
    assert report.restored == BOTH[:1] and report.failed == BOTH[1:]
    assert board.calls.count(("start", BOTH[1])) == 1


def test_interrupt_rolls_back_before_propagating():
    board = Board(running=BOTH)

    def runner(argv, timeout):
        if argv == ("count",):
            raise KeyboardInterrupt
        return board.runner(argv, timeout)

    with pytest.raises(KeyboardInterrupt):
        acquire(ownership(*BOTH), runner)
    assert board.running == set(BOTH)


def test_runner_routes_approved_probes_and_keeps_arguments_separate(monkeypatch):
    import subprocess

    def invoke(argv, **kwargs):
        assert kwargs["cwd"] == "/" and "BOTLAB_HIL_GATEWAY_TOKEN" not in kwargs["env"]
        assert argv[-5:] == ["ros-writers", "/topic", "/driver", "pkg/msg/Setpoint", "6"]
        assert argv[-7] == "/path with spaces/setup.bash" and argv[-6].endswith("ownership_probe.py")
        assert all("/path with spaces" not in item for item in argv[:-7])
        return subprocess.CompletedProcess(argv, 0, "0\n")

    assert run_command(["omo-probe", "systemd", "*.service"], 5).returncode == 2
    assert run_command(["omo-probe", "ros-writers", "relative_path"], 5).returncode != 0
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", "test-token")
    monkeypatch.setattr(subprocess, "run", invoke)
    assert run_command(["omo-probe", "ros-writers", "/path with spaces/setup.bash",
                        "/topic", "/driver", "pkg/msg/Setpoint", "6"], 7) == CommandResult(0, "0\n")


def test_unknown_state_after_a_stop_requires_manual_verification():
    board = Board(running=BOTH)
    clock = Clock()

    def runner(argv, timeout):
        result = board.runner(argv, timeout)
        if argv == ("stop", BOTH[1]):
            board.fail["running", BOTH[1]] = 2
        return result

    with pytest.raises(AuthorityError, match="not restored: policy_runtime"):
        acquire(ownership(*BOTH), runner, clock=clock, sleep=clock.sleep)
    assert board.running == {BOTH[0]} and ("start", BOTH[1]) not in board.calls
    assert ("count",) not in board.calls


def test_cancel_before_second_stop_only_restores_first_writer():
    board = Board(running=BOTH)

    def still_connected():
        if BOTH[0] not in board.running:
            raise AuthorityError("disconnected")

    with pytest.raises(AuthorityError, match="disconnected"):
        acquire(ownership(*BOTH), board.runner, check=still_connected)
    assert board.running == set(BOTH)
    assert ("stop", BOTH[1]) not in board.calls and ("start", BOTH[1]) not in board.calls
