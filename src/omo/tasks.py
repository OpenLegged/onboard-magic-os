"""Board-local supervision. No network listener or browser command can create a task."""

from __future__ import annotations

import json
import math
import os
import secrets
import signal
import subprocess
import tempfile
import threading
from contextlib import contextmanager
from pathlib import Path

from botlab.hil.protocol import HilError

from . import _clock as time
from ._errors import OmoError
from .acceleration.auto import bundle_bindings, prepare_project, project_backend
from .acceleration.runtime import selection_paths
from .adapter.manifest import MANIFEST_PATH, project_settings
from .affinity import controller_cpus
from .hil.store import ControllerStore
from .manage import _check_archive, _controller, _host_environment
from .ownership_approval import require_approved
from .real.monitor import Monitor, command, heartbeat
from .wire import robot_sample


def register(commands):
    parser = commands.add_parser("task", help="supervise one local board task")
    actions = parser.add_subparsers(dest="action", required=True)
    for action in ("run", "status", "pause", "resume", "stop"):
        sub = actions.add_parser(action)
        sub.set_defaults(func=dispatch)
        sub.add_argument("--root", type=Path, required=True, help="local deployment store")
        if action == "run":
            sub.add_argument("--project-id", required=True)
            sub.add_argument("--device", required=True)
            sub.add_argument(
                "--seconds", type=float,
                help="optional run time including startup and pauses (default: no time limit)",
            )
        if action in ("run", "resume"):
            sub.add_argument("--build-id", required=True)
            sub.add_argument("--confirm-motion", action="store_true", required=True)
        if action in ("pause", "resume", "stop"):
            sub.add_argument("--task-id", required=True, help="identifier from task status")


def _write(path, data):
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as handle:
        json.dump(data, handle, allow_nan=False)
    os.replace(handle.name, path)


@contextmanager
def _exclusive(directory):
    import fcntl

    with (directory / "owner.lock").open("a") as owner:
        try:
            fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise OmoError("A task is already supervised in this store") from exc
        yield


def _directory(root):
    directory = root.resolve() / "tasks"
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    info = directory.lstat()
    if directory.is_symlink() or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise OmoError("Task directory must be private to the local operator")
    return directory


def control(directory, args):
    path = directory / "current.json"
    if not path.is_file():
        raise OmoError("No local task record")
    state = json.loads(path.read_text(encoding="utf-8"))
    if state["phase"] in {"starting", "running", "pausing", "paused", "stopping"}:
        try:
            with _exclusive(directory):
                state["phase"] = "interrupted"
        except OmoError:
            pass  # The supervisor still owns the record.
    if args.action == "status":
        return state
    if args.task_id != state["id"]:
        raise OmoError("Task identity changed")
    allowed = {"stop": {"starting", "running", "paused", "pausing"},
               "pause": {"running"}, "resume": {"paused"}}
    if state["phase"] not in allowed[args.action]:
        raise OmoError(f"Cannot {args.action} a task in {state['phase']}")
    if args.action == "pause" and state.get("stop_mode") == "damping":
        raise OmoError("Pause requires a confirmed stop. Use stop and check the physical device")
    if args.action == "resume" and (args.build_id != state["build_id"] or not args.confirm_motion):
        raise OmoError("Resume requires the original build and new motion confirmation")
    # A late request cannot affect a future task or a later pause generation.
    marker = state["id"] if args.action == "stop" else state["epoch"]
    (directory / f"{marker}.{args.action}").touch(mode=0o600)
    return {"requested": args.action, "id": state["id"]}


class BoardTask:
    """One explicit local authorization. Pause releases hardware and never freezes a sender."""

    def __init__(self, directory, args):
        if not args.confirm_motion or not args.build_id:
            raise OmoError("Explicit motion confirmation and a build are required")
        if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
            raise OmoError("--seconds must be a finite positive duration")
        self.directory = directory
        self.store = ControllerStore(args.root.resolve())
        self.project, self.build, self.device = args.project_id, args.build_id, args.device
        self.deadline = None if args.seconds is None else time.monotonic() + args.seconds
        self.cancelled = threading.Event()
        self.operator_stop = False
        self.state = {"id": secrets.token_hex(12), "project": self.project, "build_id": self.build,
                      "device": self.device, "started_at": time.time(), "seconds": args.seconds,
                      "generation": 0}

    def phase(self, phase, **details):
        self.state.update(phase=phase, epoch=secrets.token_hex(12), **details)
        _write(self.directory / "current.json", self.state)

    def requested(self, action):
        marker = self.state["id" if action == "stop" else "epoch"]
        path = self.directory / f"{marker}.{action}"
        if not path.exists():
            return False
        path.unlink()
        return True

    def stopping(self):
        if self.requested("stop"):
            self.operator_stop = True
            self.cancelled.set()
        return self.cancelled.is_set() or (self.deadline is not None and time.monotonic() >= self.deadline)

    def unpack(self, folder):
        with self.store.transaction():
            if self.store.current(self.project) != self.build:
                raise OmoError("The selected build changed")
            manifest = self.store.manifest(self.project, self.build, verify_files=True)
            _check_archive(self.store, _controller(manifest), folder, target="real")
        settings = project_settings(folder / MANIFEST_PATH)
        if settings.lifecycle is not None:
            require_approved(self.store.root, self.project, settings.lifecycle)
        return settings

    def prepare(self):
        workspace = tempfile.TemporaryDirectory(dir=self.directory)
        with workspace as name:
            # The read-only observer owns its own unpacked copy. Its exit
            # cannot change the immutable files used by the sender.
            self.unpack(Path(name))
            observer = Monitor(workspace, self.device, (self.project, self.build),
                               self.state["id"], None, lambda *a, **kw: None, _host_environment())
            try:
                if observer.blocked:
                    raise OmoError(observer.blocked)
                until = time.monotonic() + 20
                while not self.stopping():
                    now = time.monotonic()
                    if observer.process.poll() is not None or now >= until:
                        raise OmoError("Calibrated measurements required")
                    heartbeat(observer.process)
                    stamp = observer.last
                    if stamp is not None and stamp <= now:
                        return observer.stop_mode, stamp
                    self.cancelled.wait(.1)
                return None
            finally:
                observer.close()

    def segment(self, folder, stop_mode, settings, start_at):
        options = {"start_at": start_at, "confirm_motion": True, "generation": self.state["generation"],
                   "stream": self.state["id"], "stop_mode": stop_mode}
        result = None

        def read_output():
            nonlocal result
            for line in process.stdout:
                if line.startswith("omo-result: "):
                    # Never combine flags from separate reports into a successful handoff.
                    try:
                        report = json.loads(line[len("omo-result: "):])
                    except (ValueError, RecursionError):
                        report = None
                    result = report if result is None and isinstance(report, dict) else {}
                elif not line.startswith(robot_sample.PREFIX):
                    log.write(line)
                    log.flush()

        pause = False
        with (self.directory / (self.state["id"] + ".log")).open("a", encoding="utf-8") as log:
            cpus, note = controller_cpus(settings.cpu_affinity)
            if note:
                print(note, file=log, flush=True)
            if cpus:
                options["policy_cpus"] = cpus
                if settings.cpu_affinity == "auto":
                    options["policy_prefer"] = True
            env = _host_environment(ort_threads=settings.ort_threads)
            backend = project_backend()
            if backend:
                bindings = bundle_bindings(backend)
                for line in prepare_project(folder, wait=False, ort_threads=settings.ort_threads, bindings=bindings):
                    print(line, file=log, flush=True)
                if bindings is not None:
                    env["OMO_ACCELERATORS"] = selection_paths(bindings)
            process = subprocess.Popen(command(folder, self.device, options), cwd=self.directory,
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                       text=True, errors="replace", env=env)
            reader = threading.Thread(target=read_output, daemon=True)
            try:
                reader.start()
                self.phase("running", stop_mode=stop_mode)
                while process.poll() is None:
                    if self.stopping() or (pause := self.requested("pause")):
                        self.phase("pausing" if pause else "stopping")
                        if self.operator_stop and stop_mode == "damping":
                            heartbeat(process, user_stop=True)
                        break
                    heartbeat(process)
                    self.cancelled.wait(.15)
            finally:
                # Closing the lease requests shutdown. Never kill or suspend
                # the process that is responsible for the physical stop.
                process.stdin.close()
                code = process.wait()
                if reader.ident is not None:
                    reader.join()
                process.stdout.close()
        result = result or {}
        self.state["result"] = result
        lifecycle = result.get("lifecycle", {})
        if code or result.get("released") is not True or not isinstance(lifecycle, dict) or lifecycle.get("failed"):
            raise OmoError("Local task failed to confirm release. Inspect the task log before restart")
        if result.get("on_stop_completed") is True:
            if (stop_mode != "driver_stop" or result.get("stop_confirmed") is not False
                    or type(lifecycle.get("on_stop")) is not int or lifecycle["on_stop"] < 0
                    or "failed" not in lifecycle or lifecycle["failed"] is not None
                    or result.get("damping_sent") or result.get("cancelled_before_control")):
                raise OmoError("Invalid on_stop result. Inspect the task log before restart")
            # Project handoff can end a task, but never authorizes resumption.
            self.state["warning"] = "Output withdrawn and on_stop completed. Physical stop is unconfirmed"
            return False
        if result.get("stop_confirmed") is True:
            return pause
        if result.get("cancelled_before_control") is True and not result.get("damping_sent"):
            return False
        if stop_mode == "damping" and result.get("damping_sent") is True and not pause:
            # Release and physical standstill are distinct. Do not permit resume.
            self.state["warning"] = "Damping sent and authority released. Physical stop is unconfirmed"
            return False
        raise OmoError("Physical stop unconfirmed. Inspect the task log before restart")

    def run(self):
        try:
            while not self.stopping():
                start_at = time.monotonic()
                self.state.pop("result", None)
                self.state["generation"] += 1
                self.phase("starting")
                with tempfile.TemporaryDirectory(dir=self.directory) as path:
                    folder = Path(path)
                    settings = self.unpack(folder)
                    ready = self.prepare()
                    if ready is None or self.stopping():
                        break
                    stop_mode, _ = ready
                    if self.store.current(self.project) != self.build:
                        raise OmoError("Build changed before handoff")
                    if not self.segment(folder, stop_mode, settings, start_at):
                        break
                self.phase("paused")
                while not self.stopping() and not self.requested("resume"):
                    self.cancelled.wait(.1)
            self.phase("ended", ended_at=time.time())
        except BaseException as exc:
            self.phase("failed", reason=str(exc), ended_at=time.time())
            raise
        return self.state


def dispatch(args):
    if os.name != "posix":
        raise OmoError("Board task supervision requires a POSIX system")
    try:
        directory = _directory(args.root)
        if args.action == "run":
            with _exclusive(directory):
                task = BoardTask(directory, args)
                previous = {}
                try:
                    for sig in (signal.SIGTERM, signal.SIGINT):
                        previous[sig] = signal.signal(sig, lambda *_: task.cancelled.set())
                    state = task.run()
                finally:
                    for sig, handler in previous.items():
                        signal.signal(sig, handler)
        else:
            state = control(directory, args)
        print(json.dumps(state))
        return 2 if state.get("warning") else 0
    except (OSError, ValueError, HilError) as exc:
        raise OmoError(str(exc)) from exc
