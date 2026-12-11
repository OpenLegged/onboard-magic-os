"""Management of the control host on its device, over the adapter's own stream.

The full-controller HIL has the simulated robot in the user's browser and the
control program on the device. The browser reaches the device over one byte
pipe — the BotLab gateway carries exactly one per link — and on that pipe
the adapter's bus already speaks. So management speaks on the same stream,
on topics of its own: the relay carries none of them to ROS 2, and
:class:`Keeper` answers each request itself.

A request is JSON with an ``id`` and an ``op``; its reply carries the ``id``
and ``ok`` — with what was asked for, or with ``error``. What the device
says unasked is a notice: an event, such as a run that ended.

    status                  the service, what is deployed, the last run
    deploy.begin/chunk/end  a project as one archive, known by its SHA-256
    start                   one run of the control host on a deployed project
    stop                    end the run: interrupt, then terminate, then kill
    log                     what the run printed, from a line on

A run outlives the link: it is the device's process, and its record — on
disk — is what a page that comes back reads. Nothing is replayed: a request
the link dropped on the way is lost, and the page asks again.

Nothing here knows about a specific robot, and nothing here needs ROS 2: the
keeper sits on the stream's side of any bus.
"""

from __future__ import annotations

import base64
import hashlib
import io
import json
import os
import platform
import queue
import re
import shutil
import signal
import subprocess
import sys
import tarfile
import threading
import time
from collections import deque
from collections.abc import Callable, Iterable
from pathlib import Path

from ._errors import OmoError

#: The topic a request travels on, and the two the device answers on.
REQUEST = "omo/manage/request"
REPLY = "omo/manage/reply"
EVENT = "omo/manage/event"

#: One deployment chunk as it travels: raw bytes in base64 inside a JSON
#: envelope, a third larger than the bytes — a quarter of the bus's longest
#: message.
CHUNK = 256 * 1024
#: What one deployment may hold. The device's disk is the limit beyond this.
MAX_ARCHIVE = 512 * 1024 * 1024
MAX_FILES = 4096
MAX_PATH = 255
#: The run's last lines, kept in memory for a page that asks; the whole of it
#: is in a file beside the run's record.
KEPT_LINES = 200
#: Runs kept on disk, a record and a log each; the oldest go first.
KEPT_RUNS = 20
#: How long a run gets to end on each signal.
INTERRUPT_S = 5.0
TERMINATE_S = 2.0
KILL_S = 2.0
#: Seconds past what it asked for, before a run still going is made to end: it
#: may import, and wait for an adapter, before its first control period.
GRACE_S = 120.0
MAX_SECONDS = 24 * 3600

_ID = re.compile(r"[A-Za-z0-9_-]{1,80}")
_SHA256 = re.compile(r"[0-9a-f]{64}")

# A child of this service takes the interrupt as a host should, whatever
# disposition this service was started with: started in the background by a
# shell without job control, it inherited one ignored — and so would its host,
# on which the page's stop would wait its whole time for nothing. On Linux the
# child is told at once too if the service dies, by the kernel, so that no
# control host outlives the service that started it, whatever ended that one.
_ORPHAN_GUARD = (
    "import ctypes, os, signal, sys\n"
    "signal.signal(signal.SIGINT, signal.SIG_DFL)\n"
    "if sys.platform.startswith('linux'):\n"
    "    ctypes.CDLL(None).prctl(1, signal.SIGINT, 0, 0, 0)  # PR_SET_PDEATHSIG\n"
    "os.execvp(sys.argv[1], sys.argv[1:])\n"
)


class Refused(OmoError):
    """A request the device answers with its reason, and does nothing for."""


# -- the archive ---------------------------------------------------------------


def _relative(name: str) -> str:
    """A project-relative path, as the runtime opens one: no root, no way up,
    no empty step, and the same bytes on every device."""
    if not name or len(name) > MAX_PATH or "\\" in name or "\x00" in name or name.startswith("/"):
        raise Refused(f"{name!r} is not a project-relative path")
    try:
        name.encode("utf-8")
    except UnicodeEncodeError as error:
        raise Refused(f"{name!r} is not UTF-8 text") from error
    if any(part in ("", ".", "..") for part in name.split("/")):
        raise Refused(f"{name!r} is not a project-relative path")
    return name


#: One block of an archive, and the record Python's ``tarfile`` pads one to.
BLOCK = 512
RECORD = 10240


def _octal(number: int, width: int) -> bytes:
    """A number as a tar header carries it: octal digits, then a NUL."""
    return f"{number:0{width - 1}o}".encode("ascii") + b"\0"


def _split(name: str) -> tuple[bytes, bytes]:
    """A name past the header's 100 bytes, as ustar carries it: split at a
    slash into a prefix of at most 155 bytes and a rest of at most 100 — at
    the first slash that fits, as Python's ``tarfile`` splits it."""
    parts = name.split("/")
    for cut in range(1, len(parts)):
        prefix, rest = "/".join(parts[:cut]).encode(), "/".join(parts[cut:]).encode()
        if len(prefix) <= 155 and len(rest) <= 100:
            return prefix, rest
    raise Refused(f"{name!r} does not fit a tar header")


def _header(name: str, size: int) -> bytes:
    """A regular file's ustar header, written here rather than by
    ``tarfile``: every field fixed — no owner, no time, nothing of the
    machine that built it — so that a port in another language writes the
    same bytes, whatever version reads them."""
    if size >= 8**11:
        raise Refused(f"{name!r} is too large for an archive: {size} bytes")
    short = name.encode("utf-8")
    prefix = b""
    if len(short) > 100:
        prefix, short = _split(name)
    head = b"".join(
        (
            short.ljust(100, b"\0"),
            _octal(0o644, 8),
            _octal(0, 8),
            _octal(0, 8),
            _octal(size, 12),
            _octal(0, 12),
            b"        ",  # the checksum, over these bytes as they are with it blank
            b"0",
            b"\0" * 100,
            b"ustar\x0000",
            b"\0" * 32,
            b"\0" * 32,
            b"\0" * 8,  # a device's numbers: none, for a file
            b"\0" * 8,
            prefix.ljust(155, b"\0"),
            b"\0" * 12,
        )
    )
    assert len(head) == BLOCK
    checksum = f"{sum(head):06o}".encode("ascii") + b"\0 "
    return head[:148] + checksum + head[156:]


def pack_archive(files: Iterable[tuple[str, bytes]]) -> bytes:
    """The archive a deployment travels as: an uncompressed ustar archive of
    regular files under their project-relative paths, saying nothing of who
    built it or when. The same files make the same bytes, so a digest of the
    archive names a version."""
    out = bytearray()
    for path, content in files:
        name = _relative(path)
        out += _header(name, len(content))
        out += content
        out += b"\0" * (-len(content) % BLOCK)
    out += b"\0" * (2 * BLOCK)
    out += b"\0" * (-len(out) % RECORD)
    return bytes(out)


def unpack_archive(data: bytes, where: Path) -> list[str]:
    """Write the archive's files under ``where`` and name them. Regular files
    only, each at a project-relative path, readable by anyone and writable by
    its owner alone. A link, a device, a path out of the tree, a second file
    at one path: the whole archive is refused, and what was written is for
    the caller to remove — it is into an empty folder of its own that this
    is asked to write."""
    written: list[str] = []
    try:
        with tarfile.open(fileobj=io.BytesIO(data), mode="r:") as archive:
            seen: set[str] = set()
            while True:
                member = archive.next()
                if member is None:
                    break
                if not member.isfile():
                    raise Refused(f"{member.name!r} is not a regular file")
                path = _relative(member.name)
                if path in seen:
                    raise Refused(f"two files at {path}")
                seen.add(path)
                if len(seen) > MAX_FILES:
                    raise Refused(f"more than {MAX_FILES} files")
                source = archive.extractfile(member)
                if source is None:
                    raise Refused(f"{path} has no content")
                target = where / path
                target.parent.mkdir(parents=True, exist_ok=True)
                left = member.size
                with source, open(target, "wb") as out:
                    while left > 0:
                        piece = source.read(min(CHUNK, left))
                        if not piece:
                            raise Refused(f"{path} is shorter than it says it is")
                        out.write(piece)
                        left -= len(piece)
                os.chmod(target, 0o644)
                written.append(path)
    except tarfile.TarError as error:
        raise Refused(f"not an archive: {error}") from error
    except OSError as error:
        raise Refused(f"cannot write the project: {error}") from error
    return written


# -- what is deployed, and what ran ---------------------------------------------


class Store:
    """The service's files under a root. ``projects/ID/SHA256/`` is a project
    as the runtime opens it and ``projects/ID/SHA256.json`` what was told of
    it; ``runs/N.json`` and ``runs/N.log`` are a run's record and what it
    printed; ``incoming/`` holds the halves of deployments on their way."""

    def __init__(self, root: Path) -> None:
        self.root = Path(root)
        self.projects = self.root / "projects"
        self.runs = self.root / "runs"
        self.incoming = self.root / "incoming"

    def prepare(self) -> None:
        for folder in (self.projects, self.runs, self.incoming):
            folder.mkdir(parents=True, exist_ok=True)
        for stale in self.incoming.glob("*.part"):
            stale.unlink()

    def listed(self) -> list[dict]:
        """Every deployment that is whole, oldest first."""
        found = []
        if not self.projects.is_dir():
            return found
        for meta in sorted(self.projects.glob("*/*.json")):
            try:
                record = json.loads(meta.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            if not isinstance(record, dict):
                continue
            sha256 = record.get("sha256")
            if isinstance(sha256, str) and self.folder(str(meta.parent.name), sha256).is_dir():
                record["project"] = meta.parent.name
                found.append(record)
        return sorted(found, key=lambda record: (record.get("deployed_at") or 0, record["project"]))

    def deployed(self, project: str, sha256: str | None = None) -> dict | None:
        """The deployment named, or — no digest given — the latest of a project."""
        candidates = [
            record for record in self.listed() if record["project"] == project
            and (sha256 is None or record.get("sha256") == sha256)
        ]
        return candidates[-1] if candidates else None

    def folder(self, project: str, sha256: str) -> Path:
        return self.projects / project / sha256

    def deploy(self, project: str, name: str, sha256: str, data: bytes) -> dict:
        """Put an archive's files where a run opens them. The same archive
        deployed twice is the one deployment: nothing is written again."""
        found = self.deployed(project, sha256)
        if found is not None:
            return found
        self.projects.joinpath(project).mkdir(parents=True, exist_ok=True)
        # A folder without its record is one a deployment did not finish writing.
        shutil.rmtree(self.folder(project, sha256), ignore_errors=True)
        staging = self.projects / project / f".staging-{sha256}"
        shutil.rmtree(staging, ignore_errors=True)
        try:
            files = unpack_archive(data, staging)
            record = {
                "project": project,
                "name": name,
                "sha256": sha256,
                "bytes": len(data),
                "files": len(files),
                "deployed_at": time.time(),
            }
            os.replace(staging, self.folder(project, sha256))
        except BaseException:
            shutil.rmtree(staging, ignore_errors=True)
            raise
        meta = self.projects / project / f"{sha256}.json"
        half = meta.with_name(f"{sha256}.json.half")
        half.write_text(json.dumps(record), encoding="utf-8")
        os.replace(half, meta)
        return record


class _Incoming:
    """A deployment on its way: announced, not yet whole."""

    def __init__(self, project: str, name: str, sha256: str, size: int, part: Path) -> None:
        self.project = project
        self.name = name
        self.sha256 = sha256
        self.size = size
        self.part = part
        self.received = 0
        self.digest = hashlib.sha256()


class _Run:
    """A run going: its record as the page reads it, its process, what it
    printed. ``done`` is set once the record says how it ended."""

    def __init__(self, record: dict, process: subprocess.Popen, log) -> None:
        self.record = record
        self.process = process
        self.log = log
        self.done = threading.Event()
        self.lines: deque[str] = deque(maxlen=KEPT_LINES)
        self.printed = 0  # lines in all, kept or not
        #: Who set out to end it — the page, the service, the watchdog — and
        #: whether it took more than an interrupt.
        self.ended_by: str | None = None
        self.forced = False
        self._lock = threading.Lock()

    def feed(self, line: str) -> None:
        with self._lock:
            self.printed += 1
            self.lines.append(line)
            self.log.write(line + "\n")
            self.log.flush()

    def tail(self) -> list[list]:
        """The lines kept, each with its number: the first of them is not the first of the run."""
        with self._lock:
            lines = list(self.lines)
        first = self.printed - len(lines)
        return [[first + index, line] for index, line in enumerate(lines)]


def _version() -> str:
    """The version of the package that is running — this one rides a source
    tree whose version is botlab-python's — read where it runs from, else
    where it was installed."""
    pyproject = Path(__file__).resolve().parents[2] / "pyproject.toml"
    try:
        for line in pyproject.read_text(encoding="utf-8").splitlines():
            if line.startswith("version"):
                return line.split("=", 1)[1].strip().strip("\"'")
    except OSError:
        pass
    try:
        from importlib.metadata import version

        return version("botlab-python")
    except Exception:  # not installed either: it is a source tree on a path
        return "unknown"


def host_command(folder: Path, seconds: float, timeout: float, namespace: str = "/omo") -> list[str]:
    """``omo ros host`` on a deployed project, from this service's own
    interpreter and environment — so it speaks to the relay that started it,
    on the same graph, and nowhere else. Started through the guard, that it
    takes an interrupt whatever this service does with one."""
    host = [sys.executable, "-u", "-m", "omo", "ros", "host", str(folder)]
    host += ["--seconds", repr(seconds), "--timeout", repr(timeout), "--namespace", namespace]
    return [sys.executable, "-u", "-c", _ORPHAN_GUARD, *host]


# -- the keeper -----------------------------------------------------------------


def _text(request: dict, key: str, pattern: re.Pattern, what: str) -> str:
    value = request.get(key)
    if not isinstance(value, str) or not pattern.fullmatch(value):
        raise Refused(f"{key} must be {what}")
    return value


def _number(request: dict, key: str, least: float, most: float) -> float:
    value = request.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not least <= value <= most:
        raise Refused(f"{key} must be a number from {least:g} to {most:g}")
    return value


def _how_it_ended(run: _Run, code: int) -> str:
    """From the exit status and from who set out to end it. A run that was
    interrupted ended by the page's word or the service's; one that had to be
    terminated was made to."""
    if code == 0:
        return "finished"
    if code in (-signal.SIGINT, 130) and not run.forced:
        return "stopped"
    if run.ended_by is not None or code in (-signal.SIGTERM, -signal.SIGKILL):
        return "killed"
    return "failed" if code == 1 else "crashed"


def _why(run: _Run, ended: str, code: int) -> str | None:
    """The host's own words where it had some: how its run ended, or the error
    that stopped it opening. Otherwise what the status says."""
    for line in reversed([kept[1] for kept in run.tail()]):
        if line.startswith(("host: ", "omo: error: ")):
            return line.split(" ", 1)[1]
    if code == 0:
        return None
    if code < 0:
        return f"ended by signal {-code}"
    return f"exit code {code}"


class Keeper:
    """Answers management on ``bus`` — the adapter's side of the stream — for
    the device this runs on. Requests are taken one at a time, on a thread of
    their own: the bus's spin only hands them over. The control host it starts
    is a process of this device, kept in the root and ended by the page's
    word, by its own time running out, or by the service's end."""

    def __init__(
        self,
        bus,
        root: Path,
        *,
        command: Callable[[Path, float, float], list[str]] = host_command,
        ros: str | None = None,
        namespace: str = "/omo",
        timeout: float = 5.0,
        grace: float = GRACE_S,
    ) -> None:
        self._bus = bus
        self._store = Store(root)
        self._command = command
        self._ros = ros
        self._namespace = namespace
        self._timeout = timeout
        self._grace = grace
        self._queue: queue.Queue = queue.Queue()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._run: _Run | None = None
        self._last: dict | None = None
        self._incoming: _Incoming | None = None
        self._ops = {
            "status": self._status,
            "deploy.begin": self._deploy_begin,
            "deploy.chunk": self._deploy_chunk,
            "deploy.end": self._deploy_end,
            "start": self._start,
            "stop": self._stop,
            "log": self._log,
        }

    def start(self) -> None:
        self._store.prepare()
        self._sweep()
        self._recall()
        self._bus.subscribe(REQUEST, self._asked)
        self._thread = threading.Thread(target=self._work, name="omo-manage", daemon=True)
        self._thread.start()

    def close(self) -> None:
        """Answer what was asked, end a run that is going, and stop."""
        thread = self._thread
        if thread is None:
            return
        self._thread = None
        self._queue.put(None)
        thread.join(INTERRUPT_S + TERMINATE_S + KILL_S + 5)
        with self._lock:
            run = self._run
        if run is not None:
            self._end(run, "service")

    @property
    def running(self) -> bool:
        with self._lock:
            return self._run is not None

    # -- what comes over the bus ----------------------------------------------

    def _asked(self, text: str) -> None:
        """A frame on the request topic: a request if it names itself, and
        then queued; what does not is dropped — there is nobody to answer to."""
        try:
            request = json.loads(text)
        except ValueError:
            return
        if (
            not isinstance(request, dict)
            or isinstance(request.get("id"), bool)
            or not isinstance(request.get("id"), int)
            or not isinstance(request.get("op"), str)
        ):
            return
        self._queue.put(lambda: self._answer(request))

    def _work(self) -> None:
        while True:
            asked = self._queue.get()
            if asked is None:
                return
            asked()

    def _answer(self, request: dict) -> None:
        try:
            op = self._ops.get(request["op"])
            if op is None:
                raise Refused(f"no such request: {request['op']}")
            answer = {"ok": True, **op(request)}
        except Refused as error:
            answer = {"ok": False, "error": str(error)}
        except Exception as error:  # the service's own fault, said as whose it is
            answer = {"ok": False, "error": f"the service failed: {type(error).__name__}: {error}"}
        self._bus.publish(REPLY, json.dumps({"id": request["id"], **answer}))

    def _notice(self, event: str, **what) -> None:
        """What the device says unasked — to whoever is listening, and to
        nobody if the link is down: it is all in the record a page reads."""
        self._bus.publish(EVENT, json.dumps({"event": event, **what}))

    # -- the requests ----------------------------------------------------------

    def _status(self, request: dict) -> dict:
        with self._lock:
            run = self._run.record if self._run is not None else self._last
        return {
            "service": "omo",
            "version": _version(),
            "python": platform.python_version(),
            "ros": self._ros,
            "namespace": self._namespace,
            "root": str(self._store.root),
            "chunk": CHUNK,
            "projects": self._store.listed(),
            "run": run,
        }

    def _deploy_begin(self, request: dict) -> dict:
        project = _text(request, "project", _ID, "the project's id: 1–80 of letters, digits, _ or -")
        name = request.get("name")
        if not isinstance(name, str) or not 1 <= len(name) <= 256:
            raise Refused("name must be the project's name, 1–256 characters")
        sha256 = _text(request, "sha256", _SHA256, "the archive's SHA-256, 64 hex digits")
        size = _number(request, "bytes", 1, MAX_ARCHIVE)
        _number(request, "files", 1, MAX_FILES)
        found = self._store.deployed(project, sha256)
        if found is not None:
            return {"have": True, "project": found}
        # Announced anew: whatever was on its way before is let go.
        self._drop_incoming()
        part = self._store.incoming / f"{sha256}.part"
        with open(part, "wb"):
            pass
        self._incoming = _Incoming(project, name, sha256, int(size), part)
        return {"have": False, "chunk": CHUNK}

    def _deploy_chunk(self, request: dict) -> dict:
        incoming = self._incoming
        data = request.get("data")
        if incoming is None or not isinstance(data, str):
            raise Refused("no deployment was announced")
        try:
            piece = base64.b64decode(data, validate=True)
        except (ValueError, TypeError) as error:
            raise Refused("data must be base64") from error
        if incoming.received + len(piece) > incoming.size:
            self._drop_incoming()
            raise Refused("more bytes than were announced")
        with open(incoming.part, "ab") as out:
            out.write(piece)
        incoming.received += len(piece)
        incoming.digest.update(piece)
        return {"received": incoming.received}

    def _deploy_end(self, request: dict) -> dict:
        incoming, self._incoming = self._incoming, None
        if incoming is None:
            raise Refused("no deployment was announced")
        try:
            if incoming.received != incoming.size:
                raise Refused(f"{incoming.size - incoming.received} bytes short of what was announced")
            if incoming.digest.hexdigest() != incoming.sha256:
                raise Refused("what arrived does not hash to what was announced")
            data = incoming.part.read_bytes()
        except BaseException:
            incoming.part.unlink(missing_ok=True)
            raise
        try:
            record = self._store.deploy(incoming.project, incoming.name, incoming.sha256, data)
        finally:
            incoming.part.unlink(missing_ok=True)
        return {"project": record}

    def _drop_incoming(self) -> None:
        incoming, self._incoming = self._incoming, None
        if incoming is not None:
            incoming.part.unlink(missing_ok=True)

    def _start(self, request: dict) -> dict:
        project = _text(request, "project", _ID, "the project's id: 1–80 of letters, digits, _ or -")
        sha256 = request.get("sha256")
        if sha256 is not None:
            sha256 = _text(request, "sha256", _SHA256, "a SHA-256, 64 hex digits")
        seconds = _number(request, "seconds", 1e-3, MAX_SECONDS)
        timeout = _number(request, "timeout", 0.1, 60.0) if "timeout" in request else self._timeout
        deployed = self._store.deployed(project, sha256)
        if deployed is None:
            wanted = f"{project}" + (f" at {sha256[:12]}" if sha256 else "")
            raise Refused(f"nothing is deployed as {wanted}")
        folder = self._store.folder(project, deployed["sha256"])
        number = self._next_run_number()
        with self._lock:
            if self._run is not None:
                raise Refused(f"a run is going (run {self._run.record['id']})")
            run = self._launch(deployed, folder, seconds, timeout, number)
            self._run = run
        threading.Thread(target=self._watch, args=(run,), daemon=True).start()
        return {"run": dict(run.record)}

    def _launch(
        self, deployed: dict, folder: Path, seconds: float, timeout: float, number: int
    ) -> _Run:
        self._store.prepare()
        log = open(self._store.runs / f"{number}.log", "w", encoding="utf-8")
        try:
            process = subprocess.Popen(
                self._command(folder, seconds, timeout),
                cwd=str(folder),
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                env={**os.environ, "PYTHONUNBUFFERED": "1"},
            )
        except OSError as error:
            log.close()
            raise Refused(f"cannot start the control host: {error}") from error
        record = {
            "id": number,
            "project": deployed["project"],
            "name": deployed.get("name"),
            "sha256": deployed["sha256"],
            "seconds": seconds,
            "state": "running",
            "pid": process.pid,
            "started_at": time.time(),
        }
        return _Run(record, process, log)

    def _next_run_number(self) -> int:
        numbers = [0]
        for meta in self._store.runs.glob("*.json"):
            if meta.stem.isdigit():
                numbers.append(int(meta.stem))
        with self._lock:
            if self._last is not None:
                numbers.append(self._last["id"])
        return max(numbers) + 1

    def _stop(self, request: dict) -> dict:
        with self._lock:
            run = self._run
        if run is None:
            return {"run": self._last}
        return {"run": self._end(run, "page")}

    def _end(self, run: _Run, by: str) -> dict:
        """End a run: its process is interrupted — as Ctrl-C would — and
        given time to end by that; terminated, then killed, if it does not."""
        run.ended_by = by
        try:
            run.process.send_signal(signal.SIGINT)
            if not run.done.wait(INTERRUPT_S):
                run.forced = True
                self._force(run)
        except OSError:
            pass  # gone already: its record is being written
        run.done.wait(KILL_S + 1)
        return run.record

    def _force(self, run: _Run) -> None:
        """Terminate a run, and kill it if even that does not end it."""
        try:
            run.process.terminate()
            if not run.done.wait(TERMINATE_S):
                run.process.kill()
        except OSError:
            pass

    def _log(self, request: dict) -> dict:
        after = _number(request, "after", 0, 1e12) if "after" in request else 0
        most = _number(request, "max", 1, KEPT_LINES) if "max" in request else KEPT_LINES
        with self._lock:
            run = self._run if self._run is not None else None
            last = self._last
        if run is not None:
            tail, printed = run.tail(), run.printed
        elif last is not None:
            tail, printed = last.get("lines", []), (last.get("lines") or [[-1]])[-1][0] + 1
        else:
            tail, printed = [], 0
        lines = [kept for kept in tail if kept[0] >= after][: int(most)]
        return {"lines": lines, "printed": printed, "run": (run.record["id"] if run else (last or {}).get("id"))}

    # -- the run, watched ------------------------------------------------------

    def _watch(self, run: _Run) -> None:
        """Read what the run prints until it ends, then write down how. Past
        its time and the grace it is made to end whether or not it is still
        printing: the watch is a timer of its own, not a wait after the last
        line — a run hung before its first line is ended all the same."""
        left = run.record["started_at"] + self._grace + run.record["seconds"] - time.time()
        overdue = threading.Timer(max(0.0, left), self._overdue, args=(run,))
        overdue.daemon = True
        overdue.start()
        assert run.process.stdout is not None
        for line in run.process.stdout:
            run.feed(line.rstrip("\n"))
        try:
            code = run.process.wait()
        finally:
            overdue.cancel()
        run.log.close()
        ended = _how_it_ended(run, code)
        ended_at = time.time()
        # A new record, whole: a page reading the old one never sees it half changed.
        record = {
            **run.record,
            "state": "ended",
            "ended": ended,
            "by": run.ended_by if ended in ("stopped", "killed") else None,
            "reason": _why(run, ended, code),
            "exit_code": code if code >= 0 else None,
            "signal": -code if code < 0 else None,
            "ended_at": ended_at,
            "wall": round(ended_at - run.record["started_at"], 3),
            "lines": run.tail()[-8:],
        }
        with self._lock:
            if self._run is run:
                self._run = None
            self._last = record
            run.record = record
        self._keep(record)
        run.done.set()
        self._notice("run.ended", run=record)

    def _overdue(self, run: _Run) -> None:
        """Still going past its time and the grace: its own end is not
        coming — unless the page or the service is already ending it."""
        if run.ended_by is not None:
            return
        run.ended_by, run.forced = "watchdog", True
        self._force(run)

    def _keep(self, record: dict) -> None:
        """The record on disk; the runs before the last few are let go."""
        try:
            self._store.prepare()
            path = self._store.runs / f"{record['id']}.json"
            half = path.with_name(f"{path.name}.half")
            half.write_text(json.dumps(record), encoding="utf-8")
            os.replace(half, path)
            for old in self._store.runs.glob("*"):
                if old.stem.isdigit() and int(old.stem) <= record["id"] - KEPT_RUNS:
                    old.unlink(missing_ok=True)
        except OSError:
            pass  # the record is told over the stream all the same

    def _recall(self) -> None:
        """The last run's record is what a page is told of the last run —
        here too, in a service that was started again since it ended."""
        records = [meta for meta in self._store.runs.glob("*.json") if meta.stem.isdigit()]
        if not records:
            return
        try:
            record = json.loads(max(records, key=lambda meta: int(meta.stem)).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return
        if isinstance(record, dict) and isinstance(record.get("id"), int):
            self._last = record

    def _sweep(self) -> None:
        """Runs an earlier service left going did not survive it: their record
        says so now, instead of a run that is going and never ends."""
        for meta in self._store.runs.glob("*.json"):
            try:
                record = json.loads(meta.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            if not isinstance(record, dict) or record.get("state") != "running":
                continue
            record.update(
                state="ended",
                ended="lost",
                reason="the service was restarted under it; it did not run on",
                lines=record.get("lines", []),
            )
            meta.write_text(json.dumps(record), encoding="utf-8")
