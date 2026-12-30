"""Interactive PTY terminals: the manager, the management ops and their cleanup."""
from __future__ import annotations

import base64
import os
import signal
import sys
import time

import pytest

from omo import manage, terminal
from omo.terminal import MAX_INPUT, MAX_READ, TerminalManager
from tests.omo.test_manage import Managed

pytestmark = pytest.mark.skipif(
    not terminal.is_supported(), reason="interactive PTY requires POSIX pty and termios",
)


class Recorder:
    """Collect terminal events from the manager, thread-safely."""

    def __init__(self) -> None:
        import threading

        self.events: list[dict] = []
        self._cv = threading.Condition()

    def emit(self, event: dict) -> None:
        with self._cv:
            self.events.append(event)
            self._cv.notify_all()

    def wait_output(self, session: str, needle: bytes, timeout: float = 10.0) -> bytes:
        data = bytearray()
        deadline = time.monotonic() + timeout
        with self._cv:
            while True:
                kept = []
                for event in self.events:
                    if event.get("event") == "terminal.output" and event.get("session") == session:
                        data.extend(base64.b64decode(event["data"]))
                    else:
                        kept.append(event)
                self.events[:] = kept
                if needle in data:
                    return bytes(data)
                left = deadline - time.monotonic()
                if left <= 0:
                    raise AssertionError(f"missing output {needle!r}; saw {bytes(data)[-500:]!r}")
                self._cv.wait(min(left, 0.1))

    def wait_event(self, event: str, session: str, timeout: float = 10.0) -> dict:
        deadline = time.monotonic() + timeout
        with self._cv:
            while True:
                for index, item in enumerate(self.events):
                    if item.get("event") == event and item.get("session") == session:
                        return self.events.pop(index)
                left = deadline - time.monotonic()
                if left <= 0:
                    raise AssertionError(f"missing event {event}; saw {self.events!r}")
                self._cv.wait(min(left, 0.1))


class PageRecorder:
    """Read terminal events as the page receives them on the management stream."""

    def __init__(self, held: Managed) -> None:
        self.held = held

    def _take(self, predicate) -> dict | None:
        for index, notice in enumerate(self.held.notices):
            if predicate(notice):
                return self.held.notices.pop(index)
        return None

    def wait_output(self, session: str, needle: bytes, timeout: float = 10.0) -> bytes:
        data = bytearray()
        deadline = time.monotonic() + timeout
        while needle not in data:
            kept = []
            for notice in self.held.notices:
                if notice.get("event") == "terminal.output" and notice.get("session") == session:
                    data.extend(base64.b64decode(notice["data"]))
                else:
                    kept.append(notice)
            self.held.notices[:] = kept
            if needle in data:
                return bytes(data)
            assert self.held.page.gone is None, f"the link dropped: {self.held.page.gone}"
            assert time.monotonic() < deadline, f"missing output {needle!r}; saw {bytes(data)[-500:]!r}"
            self.held.page.spin(0.05)
        return bytes(data)

    def wait_event(self, event: str, session: str, timeout: float = 10.0) -> dict:
        deadline = time.monotonic() + timeout
        while True:
            found = self._take(
                lambda notice: notice.get("event") == event and notice.get("session") == session
            )
            if found is not None:
                return found
            assert self.held.page.gone is None, f"the link dropped: {self.held.page.gone}"
            assert time.monotonic() < deadline, f"missing event {event}; saw {self.held.notices!r}"
            self.held.page.spin(0.05)


def encoded(data: bytes) -> str:
    return base64.b64encode(data).decode("ascii")


def soon(done, seconds: float = 10.0) -> None:
    limit = time.monotonic() + seconds
    while not done():
        assert time.monotonic() < limit, "it never happened"
        time.sleep(0.02)


def pid_exists(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    # macOS has no procfs. A successful signal 0 already established liveness.
    return sys.platform != "linux" or os.path.exists(f"/proc/{pid}")


def wait_pid_file(path, timeout: float = 10.0) -> int:
    limit = time.monotonic() + timeout
    while True:
        if path.exists():
            text = path.read_text(encoding="utf-8").strip()
            if text.isdigit():
                return int(text)
        assert time.monotonic() < limit, "the terminal child did not write its pid"
        time.sleep(0.02)


def pid_writer(path) -> list[str]:
    script = (
        "import os, time\n"
        f"open({str(path)!r}, 'w', encoding='utf-8').write(str(os.getpid()))\n"
        "time.sleep(60)\n"
    )
    return [sys.executable, "-u", "-c", script]


@pytest.fixture
def managed_shell(tmp_path):
    held = Managed(tmp_path / "serve", terminal_command=["/bin/sh"])
    held.connect()
    try:
        yield held
    finally:
        held.close()


# -- TerminalManager directly --------------------------------------------------


def test_terminal_output_echo_resize_and_natural_exit():
    recorder = Recorder()
    manager = TerminalManager(recorder.emit, shell_cmd=["/bin/sh"])
    try:
        opened = manager.open()
        session = opened["session"]
        assert opened == {"session": session, "shell": "/bin/sh", "cols": 80, "rows": 24}
        assert session and manager.sessions == {session: manager.sessions[session]}

        manager.write(session, encoded(b"echo hello-terminal\n"))
        output = recorder.wait_output(session, b"hello-terminal")
        assert b"echo hello-terminal" in output

        assert manager.resize(session, 100, 40) == {"cols": 100, "rows": 40}
        manager.write(session, encoded(b"stty size\n"))
        assert b"40 100" in recorder.wait_output(session, b"40 100")

        manager.write(session, encoded(b"exit 0\n"))
        exited = recorder.wait_event("terminal.exit", session)
        assert exited == {
            "event": "terminal.exit", "session": session, "exit_code": 0, "signal": None,
        }
        soon(lambda: session not in manager.sessions)
    finally:
        manager.close_all()


def test_ctrl_c_interrupts_the_terminal_child():
    recorder = Recorder()
    manager = TerminalManager(recorder.emit, shell_cmd=["/bin/sh", "-c", "exec sleep 100"])
    try:
        session = manager.open()["session"]
        time.sleep(0.2)
        manager.write(session, encoded(b"\x03"))
        exited = recorder.wait_event("terminal.exit", session)
        assert exited["exit_code"] is None
        assert exited["signal"] == int(signal.SIGINT)
    finally:
        manager.close_all()


def test_reader_chunks_large_output_and_preserves_environment(monkeypatch):
    recorder = Recorder()
    script = (
        "import os\n"
        "print('term=' + os.environ.get('TERM', ''))\n"
        "print('color=' + os.environ.get('COLORTERM', ''))\n"
        "print('x' * 40000)\n"
        "print('done-marker')\n"
    )
    manager = TerminalManager(
        recorder.emit, shell_cmd=[sys.executable, "-u", "-c", script],
    )
    try:
        session = manager.open()["session"]
        chunks = []
        deadline = time.monotonic() + 10
        with recorder._cv:
            while not any(event.get("event") == "terminal.exit" for event in recorder.events):
                assert time.monotonic() < deadline
                recorder._cv.wait(0.1)
        output = bytearray()
        for event in list(recorder.events):
            if event.get("event") == "terminal.output":
                raw = base64.b64decode(event["data"])
                assert len(raw) <= MAX_READ
                chunks.append(raw)
                output.extend(raw)
        assert b"term=xterm-256color" in output
        assert b"color=truecolor" in output
        assert b"done-marker" in output
        assert chunks and max(map(len, chunks)) <= MAX_READ
        assert recorder.wait_event("terminal.exit", session)["exit_code"] == 0
    finally:
        manager.close_all()


def test_invalid_dimensions_and_too_many_sessions_fail_loudly(tmp_path):
    manager = TerminalManager(Recorder().emit, shell_cmd=pid_writer(tmp_path / "pid"))
    try:
        for kwargs in (
            {"cols": 19}, {"cols": 401}, {"cols": 0}, {"cols": -1},
            {"cols": True}, {"cols": "80"}, {"cols": 80.5},
            {"rows": 4}, {"rows": 201}, {"rows": 0}, {"rows": False}, {"rows": None},
        ):
            with pytest.raises(ValueError):
                manager.open(**kwargs)

        first = manager.open()["session"]
        second = manager.open()["session"]
        assert first != second
        with pytest.raises(ValueError, match="too many terminal sessions"):
            manager.open()
        manager.close(second)
        assert manager.open()["session"] != second

        with pytest.raises(ValueError):
            manager.write(first, "not base64!")
        with pytest.raises(ValueError):
            manager.write(first, encoded(b"x" * (MAX_INPUT + 1)))
        with pytest.raises(ValueError):
            manager.write("missing-session", encoded(b"x"))
        with pytest.raises(ValueError):
            manager.resize(first, 19, 24)
        with pytest.raises(ValueError):
            manager.resize("missing-session", 80, 24)
        manager.close("missing-session")
        manager.close_all()
        assert manager.sessions == {}
    finally:
        manager.close_all()


def test_close_escalates_to_kill_and_reaps_the_child(tmp_path, monkeypatch):
    monkeypatch.setattr(terminal, "HUP_WAIT", 0.1)
    monkeypatch.setattr(terminal, "TERM_WAIT", 0.1)
    monkeypatch.setattr(terminal, "KILL_WAIT", 0.5)
    pid_file = tmp_path / "pid"
    script = (
        "import os, signal, time\n"
        "signal.signal(signal.SIGHUP, signal.SIG_IGN)\n"
        "signal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
        f"open({str(pid_file)!r}, 'w', encoding='utf-8').write(str(os.getpid()))\n"
        "time.sleep(60)\n"
    )
    recorder = Recorder()
    manager = TerminalManager(
        recorder.emit, shell_cmd=[sys.executable, "-u", "-c", script],
    )
    try:
        session = manager.open()["session"]
        pid = wait_pid_file(pid_file)
        assert pid_exists(pid)
        manager.close(session)
        assert not pid_exists(pid)
        assert session not in manager.sessions
        exited = recorder.wait_event("terminal.exit", session)
        assert exited["exit_code"] is None and exited["signal"] == int(signal.SIGKILL)
        manager.close(session)  # idempotent
    finally:
        manager.close_all()


# -- through the management stream --------------------------------------------


def test_status_advertises_terminal_capability(managed_shell):
    reply = managed_shell.ask("status")
    assert reply["ok"]
    assert reply["capabilities"]["terminal"] == 1


def test_unsupported_platform_omits_capability_and_refuses_open(managed_shell, monkeypatch):
    monkeypatch.setattr(manage.terminal, "is_supported", lambda: False)
    status = managed_shell.ask("status")
    assert status["capabilities"].get("terminal", 0) != 1
    refused = managed_shell.ask("terminal.open")
    assert refused["ok"] is False
    assert not refused["error"].startswith("the service failed")


def test_management_open_input_resize_and_exit(managed_shell):
    recorder = PageRecorder(managed_shell)
    opened = managed_shell.ask("terminal.open", cols=120, rows=40)
    assert opened["ok"]
    session = opened["session"]
    assert session and opened["shell"] == "/bin/sh"
    assert (opened["cols"], opened["rows"]) == (120, 40)

    assert managed_shell.ask("terminal.input", session=session, data=encoded(b"echo hello\n"))["ok"]
    output = recorder.wait_output(session, b"hello")
    assert b"echo hello" in output

    resized = managed_shell.ask("terminal.resize", session=session, cols=100, rows=30)
    assert resized == {"id": resized["id"], "ok": True, "cols": 100, "rows": 30}
    assert managed_shell.ask("terminal.input", session=session, data=encoded(b"stty size\n"))["ok"]
    assert b"30 100" in recorder.wait_output(session, b"30 100")

    assert managed_shell.ask("terminal.input", session=session, data=encoded(b"exit 0\n"))["ok"]
    exited = recorder.wait_event("terminal.exit", session)
    assert (exited["exit_code"], exited["signal"]) == (0, None)
    soon(lambda: session not in managed_shell.keeper._terminals.sessions)


def test_management_ctrl_c_triggers_exit(tmp_path):
    held = Managed(
        tmp_path / "serve",
        terminal_command=["/bin/sh", "-c", "exec sleep 100"],
    )
    held.connect()
    try:
        recorder = PageRecorder(held)
        opened = held.ask("terminal.open")
        assert opened["ok"]
        session = opened["session"]
        time.sleep(0.2)
        assert held.ask("terminal.input", session=session, data=encoded(b"\x03"))["ok"]
        exited = recorder.wait_event("terminal.exit", session)
        assert exited["exit_code"] is None
        assert exited["signal"] == int(signal.SIGINT)
    finally:
        held.close()


def test_terminal_close_and_keeper_close_reclaim_children(tmp_path):
    pid_file = tmp_path / "closed-pid"
    held = Managed(tmp_path / "one", terminal_command=pid_writer(pid_file))
    held.connect()
    try:
        opened = held.ask("terminal.open")
        assert opened["ok"]
        pid = wait_pid_file(pid_file)
        assert pid_exists(pid)
        assert held.ask("terminal.close", session=opened["session"])["ok"]
        soon(lambda: not pid_exists(pid))
        # Closing an already closed or unknown session is idempotent.
        assert held.ask("terminal.close", session=opened["session"])["ok"]
        assert held.ask("terminal.close", session="term-999")["ok"]
    finally:
        held.close()

    pid_file_two = tmp_path / "keeper-pid"
    held_two = Managed(tmp_path / "two", terminal_command=pid_writer(pid_file_two))
    held_two.connect()
    try:
        opened = held_two.ask("terminal.open")
        assert opened["ok"]
        wait_pid_file(pid_file_two)
        held_two.keeper.close()
        assert held_two.keeper._terminals.sessions == {}
    finally:
        if pid_file_two.exists():
            pid = int(pid_file_two.read_text(encoding="utf-8").strip())
            soon(lambda: not pid_exists(pid))
        held_two.close()


def test_disconnect_reclaims_terminal_children(tmp_path):
    pid_file = tmp_path / "disconnect-pid"
    held = Managed(tmp_path / "serve", terminal_command=pid_writer(pid_file))
    held.connect()
    try:
        opened = held.ask("terminal.open")
        assert opened["ok"]
        pid = wait_pid_file(pid_file)
        assert pid_exists(pid)
        held.disconnect()
        soon(lambda: not pid_exists(pid), seconds=10.0)
        assert held.keeper._terminals.sessions == {}
        held.connect()
        assert held.ask("status")["ok"]
    finally:
        held.close()


def test_terminal_requests_refuse_bad_arguments(managed_shell):
    ask = managed_shell.ask
    for params in (
        {"cols": 19}, {"cols": 401}, {"cols": 0}, {"cols": -1}, {"cols": True},
        {"cols": "80"}, {"cols": 80.5},
        {"rows": 4}, {"rows": 201}, {"rows": 0}, {"rows": False},
    ):
        reply = ask("terminal.open", **params)
        assert reply["ok"] is False, (params, reply)
        assert not reply["error"].startswith("the service failed"), reply

    opened = ask("terminal.open")
    assert opened["ok"]
    session = opened["session"]
    for data in ("!!!", "aGVsbG8", 123, None):
        reply = ask("terminal.input", session=session, data=data)
        assert reply["ok"] is False, (data, reply)
        assert not reply["error"].startswith("the service failed"), reply
    for params in (
        {"session": session, "data": encoded(b"x" * (MAX_INPUT + 1))},
        {"session": "", "data": encoded(b"x")},
        {"session": "term-404", "data": encoded(b"x")},
        {"session": 1, "data": encoded(b"x")},
    ):
        reply = ask("terminal.input", **params)
        assert reply["ok"] is False, (params, reply)
        assert not reply["error"].startswith("the service failed"), reply

    for params in (
        {"session": session, "cols": 19, "rows": 24},
        {"session": session, "cols": 80, "rows": 201},
        {"session": session, "cols": True, "rows": 24},
        {"session": "term-404", "cols": 80, "rows": 24},
        {"session": "", "cols": 80, "rows": 24},
    ):
        reply = ask("terminal.resize", **params)
        assert reply["ok"] is False, (params, reply)
        assert not reply["error"].startswith("the service failed"), reply

    for params in ({}, {"session": ""}, {"session": 3}):
        reply = ask("terminal.close", **params)
        assert reply["ok"] is False, (params, reply)
        assert not reply["error"].startswith("the service failed"), reply

    # At most two concurrent sessions; closing one frees its slot.
    second = ask("terminal.open")
    assert second["ok"]
    third = ask("terminal.open")
    assert third["ok"] is False and "too many terminal sessions" in third["error"]
    assert ask("terminal.close", session=second["session"])["ok"]
    replacement = ask("terminal.open")
    assert replacement["ok"]
    assert ask("terminal.close", session=session)["ok"]
    assert ask("terminal.close", session=replacement["session"])["ok"]
