"""Interactive PTY terminals on the board, carried over the management stream.

Each session is a child process on a pseudo-terminal of its own. Output is read
by a small daemon thread and handed to ``emit`` as Base64 chunks; input arrives
as Base64 and is written whole to the PTY master. The child starts in a session
and process group of its own, and is guarded by ``PR_SET_PDEATHSIG(SIGHUP)`` on
Linux, so a dead service cannot leave a shell behind.

Only the Python standard library is used, and only POSIX platforms with
``pty`` and ``termios`` support terminals.
"""

from __future__ import annotations

import base64
import ctypes
import os
import select
import signal
import struct
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Iterable

try:
    import fcntl
    import pty
    import termios
except ImportError:  # non-POSIX platforms have no PTY support
    fcntl = pty = termios = None  # type: ignore[assignment]

#: Largest single output chunk sent over the management stream.
MAX_READ = 16384
#: Largest decoded input accepted for one ``terminal.input`` request.
MAX_INPUT = 65536
MIN_COLS, MAX_COLS = 20, 400
MIN_ROWS, MAX_ROWS = 5, 200
DEFAULT_COLS, DEFAULT_ROWS = 80, 24
DEFAULT_MAX_SESSIONS = 2

#: How long each shutdown signal gets before the next one is sent.
HUP_WAIT = 0.25
TERM_WAIT = 0.5
KILL_WAIT = 1.0
#: Read-loop poll interval, so a session being closed stops promptly.
READ_POLL = 0.05

_HUP = getattr(signal, "SIGHUP", 1)
_TERM = getattr(signal, "SIGTERM", 15)
_KILL = getattr(signal, "SIGKILL", 9)


def is_supported() -> bool:
    """Whether this platform has POSIX PTYs and terminal controls."""
    return os.name == "posix" and pty is not None and termios is not None and fcntl is not None


def _dimension(value, name: str, least: int, most: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not least <= value <= most:
        raise ValueError(f"{name} must be an integer from {least} to {most}")
    return value


def _session_id(value) -> str:
    if not isinstance(value, str) or not value:
        raise ValueError("session must be a non-empty string")
    return value


def _executable(path: str | None) -> bool:
    return bool(path) and os.path.isfile(path) and os.access(path, os.X_OK)


def _split_status(returncode: int | None) -> tuple[int | None, int | None]:
    if returncode is None:
        return None, None
    if returncode < 0:
        return None, -returncode
    return returncode, None


def _child_setup() -> None:
    """Runs in the child after ``setsid`` and before ``exec``."""
    # Make the PTY the child's controlling terminal, so Ctrl-C and job
    # control signals reach its foreground process group.
    try:
        fcntl.ioctl(0, termios.TIOCSCTTY, 0)
    except OSError:
        pass
    if sys.platform.startswith("linux"):
        try:
            libc = ctypes.CDLL(None, use_errno=True)
            libc.prctl(1, int(_HUP), 0, 0, 0)  # PR_SET_PDEATHSIG
        except Exception:
            pass


class _Session:
    def __init__(self, session_id: str, master_fd: int, process: subprocess.Popen) -> None:
        self.session_id = session_id
        self.master_fd = master_fd
        self.process = process
        self.stopping = threading.Event()
        self.lock = threading.Lock()
        self.finalized = False
        self.reader: threading.Thread | None = None


class TerminalManager:
    """A small pool of PTY terminal sessions feeding events to ``emit``."""

    def __init__(
        self,
        emit: Callable[[dict], None],
        max_sessions: int = DEFAULT_MAX_SESSIONS,
        shell_cmd: Iterable[str] | str | None = None,
    ) -> None:
        if not callable(emit):
            raise ValueError("emit must be callable")
        if (
            isinstance(max_sessions, bool)
            or not isinstance(max_sessions, int)
            or max_sessions < 1
        ):
            raise ValueError("max_sessions must be a positive integer")
        if shell_cmd is not None:
            if isinstance(shell_cmd, str):
                shell_cmd = [shell_cmd]
            else:
                shell_cmd = list(shell_cmd)
            if not shell_cmd or not all(isinstance(part, str) and part for part in shell_cmd):
                raise ValueError("shell_cmd must be a non-empty sequence of strings")
        self._emit = emit
        self._max_sessions = max_sessions
        self._shell_cmd = shell_cmd
        self._lock = threading.Lock()
        self._sessions: dict[str, _Session] = {}
        self._next_id = 0

    @property
    def sessions(self) -> dict[str, int]:
        """Active session IDs with their child PIDs."""
        with self._lock:
            return {sid: session.process.pid for sid, session in self._sessions.items()}

    def _command(self) -> list[str]:
        if self._shell_cmd is not None:
            return list(self._shell_cmd)
        candidates = [os.environ.get("SHELL"), "/bin/bash", "/bin/sh"]
        for candidate in candidates:
            if _executable(candidate):
                return [candidate, "-l"]
        raise ValueError("no executable shell found")

    @staticmethod
    def _set_winsize(fd: int, cols: int, rows: int) -> None:
        fcntl.ioctl(fd, termios.TIOCSWINSZ, struct.pack("HHHH", rows, cols, 0, 0))

    def _event(self, event: dict) -> None:
        try:
            self._emit(event)
        except Exception:
            # A disconnected page must not stop the reader from draining a PTY.
            pass

    def _output(self, session: _Session, data: bytes) -> None:
        self._event({
            "event": "terminal.output",
            "session": session.session_id,
            "data": base64.b64encode(data).decode("ascii"),
        })

    def open(self, cols: int = DEFAULT_COLS, rows: int = DEFAULT_ROWS) -> dict:
        if not is_supported():
            raise ValueError("interactive terminal is not supported on this platform")
        cols = _dimension(cols, "cols", MIN_COLS, MAX_COLS)
        rows = _dimension(rows, "rows", MIN_ROWS, MAX_ROWS)
        with self._lock:
            if len(self._sessions) >= self._max_sessions:
                raise ValueError(f"too many terminal sessions (max {self._max_sessions})")
            command = self._command()
            master_fd = slave_fd = None
            process = None
            try:
                master_fd, slave_fd = pty.openpty()
                self._set_winsize(slave_fd, cols, rows)
                env = os.environ.copy()
                env["TERM"] = "xterm-256color"
                env["COLORTERM"] = "truecolor"
                process = subprocess.Popen(
                    command,
                    stdin=slave_fd,
                    stdout=slave_fd,
                    stderr=slave_fd,
                    start_new_session=True,
                    preexec_fn=_child_setup,
                    close_fds=True,
                    env=env,
                )
            except OSError as error:
                if master_fd is not None:
                    try:
                        os.close(master_fd)
                    except OSError:
                        pass
                raise ValueError(f"cannot start terminal shell: {error}") from error
            except BaseException:
                if master_fd is not None:
                    try:
                        os.close(master_fd)
                    except OSError:
                        pass
                raise
            finally:
                if slave_fd is not None:
                    try:
                        os.close(slave_fd)
                    except OSError:
                        pass
            assert master_fd is not None and process is not None
            try:
                os.set_blocking(master_fd, False)
            except OSError:
                pass
            self._next_id += 1
            session_id = f"term-{self._next_id}"
            session = _Session(session_id, master_fd, process)
            reader = threading.Thread(
                target=self._read_loop,
                args=(session,),
                name=f"omo-terminal-{session_id}",
                daemon=True,
            )
            session.reader = reader
            self._sessions[session_id] = session
            reader.start()
            return {
                "session": session_id,
                "shell": command[0],
                "cols": cols,
                "rows": rows,
            }

    def _read_loop(self, session: _Session) -> None:
        fd = session.master_fd
        try:
            while not session.stopping.is_set():
                try:
                    readable, _, _ = select.select([fd], [], [], READ_POLL)
                except (OSError, ValueError):
                    break
                if readable:
                    try:
                        data = os.read(fd, MAX_READ)
                    except BlockingIOError:
                        data = None
                    except OSError:
                        data = b""
                    if data:
                        self._output(session, data)
                        continue
                    if data == b"":
                        break
                if session.process.poll() is not None:
                    # The child is gone; drain whatever the PTY still holds.
                    while not session.stopping.is_set():
                        try:
                            ready, _, _ = select.select([fd], [], [], 0)
                        except (OSError, ValueError):
                            break
                        if not ready:
                            break
                        try:
                            data = os.read(fd, MAX_READ)
                        except BlockingIOError:
                            break
                        except OSError:
                            data = b""
                        if not data:
                            break
                        self._output(session, data)
                    break
        except Exception:
            pass
        finally:
            if not session.stopping.is_set():
                if session.process.poll() is None:
                    if not self._wait_exit(session.process, 0.5):
                        self._terminate(session.process)
                exit_code, signal_no = _split_status(session.process.poll())
                self._finalize(session, exit_code, signal_no)

    def write(self, session_id: str, data_b64: str) -> None:
        _session_id(session_id)
        if not isinstance(data_b64, str):
            raise ValueError("data must be a Base64 string")
        try:
            data = base64.b64decode(data_b64.encode("ascii"), validate=True)
        except (ValueError, UnicodeError) as error:
            raise ValueError("invalid terminal input Base64") from error
        if len(data) > MAX_INPUT:
            raise ValueError(f"terminal input exceeds {MAX_INPUT} bytes")
        with self._lock:
            session = self._sessions.get(session_id)
        if session is None:
            raise ValueError(f"unknown terminal session: {session_id}")
        if not data:
            return
        with session.lock:
            fd = session.master_fd
            if session.finalized or fd is None:
                raise ValueError(f"unknown terminal session: {session_id}")
            view = memoryview(data)
            deadline = time.monotonic() + 5.0
            while view:
                try:
                    written = os.write(fd, view)
                except BlockingIOError:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise ValueError("terminal input timed out") from None
                    try:
                        _, writable, _ = select.select([], [fd], [], remaining)
                    except (OSError, ValueError) as error:
                        raise ValueError(f"unknown terminal session: {session_id}") from error
                    if not writable:
                        raise ValueError("terminal input timed out") from None
                    continue
                except OSError as error:
                    raise ValueError(f"cannot write terminal input: {error}") from error
                if written <= 0:
                    raise ValueError("cannot write terminal input")
                view = view[written:]

    def resize(self, session_id: str, cols: int, rows: int) -> dict:
        _session_id(session_id)
        cols = _dimension(cols, "cols", MIN_COLS, MAX_COLS)
        rows = _dimension(rows, "rows", MIN_ROWS, MAX_ROWS)
        with self._lock:
            session = self._sessions.get(session_id)
        if session is None:
            raise ValueError(f"unknown terminal session: {session_id}")
        with session.lock:
            fd = session.master_fd
            if session.finalized or fd is None:
                raise ValueError(f"unknown terminal session: {session_id}")
            try:
                self._set_winsize(fd, cols, rows)
            except OSError as error:
                raise ValueError(f"cannot resize terminal: {error}") from error
        return {"cols": cols, "rows": rows}

    @staticmethod
    def _signal_group(pid: int, sig: int) -> None:
        try:
            os.killpg(pid, sig)
        except ProcessLookupError:
            return
        except PermissionError:
            try:
                os.kill(pid, sig)
            except (ProcessLookupError, PermissionError):
                pass

    @staticmethod
    def _group_alive(pid: int) -> bool:
        try:
            os.killpg(pid, 0)
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        return True

    @staticmethod
    def _wait_exit(process: subprocess.Popen, timeout: float) -> bool:
        try:
            process.wait(timeout=timeout)
            return True
        except subprocess.TimeoutExpired:
            return False

    def _terminate(self, process: subprocess.Popen) -> None:
        pid = process.pid
        for sig, grace in ((_HUP, HUP_WAIT), (_TERM, TERM_WAIT), (_KILL, KILL_WAIT)):
            if process.poll() is not None and not self._group_alive(pid):
                break
            self._signal_group(pid, sig)
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline:
                process.poll()
                if process.poll() is not None and not self._group_alive(pid):
                    break
                time.sleep(0.01)
        if process.poll() is None:
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self._signal_group(pid, _KILL)
                try:
                    process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    pass

    def _finalize(self, session: _Session, exit_code: int | None, signal_no: int | None) -> None:
        with session.lock:
            if session.finalized:
                return
            session.finalized = True
            fd, session.master_fd = session.master_fd, None
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
        with self._lock:
            if self._sessions.get(session.session_id) is session:
                del self._sessions[session.session_id]
        self._event({
            "event": "terminal.exit",
            "session": session.session_id,
            "exit_code": exit_code,
            "signal": signal_no,
        })

    def close(self, session_id: str) -> None:
        _session_id(session_id)
        with self._lock:
            session = self._sessions.pop(session_id, None)
        if session is None:
            return
        session.stopping.set()
        self._terminate(session.process)
        reader = session.reader
        if reader is not None and reader is not threading.current_thread():
            reader.join(timeout=1.0)
        exit_code, signal_no = _split_status(session.process.poll())
        self._finalize(session, exit_code, signal_no)

    def close_all(self) -> None:
        with self._lock:
            sessions = list(self._sessions.values())
        for session in sessions:
            try:
                self.close(session.session_id)
            except Exception:
                pass
