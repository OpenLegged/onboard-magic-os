"""One compute process per selected static deployment, never a device owner.

The keeper owns the only control socket. No address, listener or project-supplied
command. A run lends it exactly three descriptors. Nothing is lent during
preparation. HIL and real share neither their sockets nor a controller instance.
"""
from __future__ import annotations

import array
import gc
import json
import os
import socket
import stat
import struct
import subprocess
import sys
import threading
from contextlib import ExitStack, contextmanager, suppress
from dataclasses import dataclass
from pathlib import Path

from . import _clock as time
from .acceleration.runtime import Selection, check_runtime_identity, selected, selection_paths
from .affinity import controller_command, controller_cpus

SUPPORTED = hasattr(socket, "SCM_RIGHTS") and hasattr(socket.socket, "sendmsg")
_LIMITS = struct.Struct("!dd")


def _stamp(path):
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode) and not stat.S_ISDIR(info.st_mode):
        raise ValueError("unexpected file in a prepared controller")
    return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns


def _identity(folder, bindings, *, ort_threads=None):
    # A newly available, revoked or replaced accelerator changes the session,
    # even for an unchanged ONNX and build id. The SDK checks its digest at open.
    files = {p: _stamp(p) for p in folder.rglob("*")}
    for choice in (*selected(ort_threads=ort_threads).values(), *(bindings or {}).values()):
        check_runtime_identity(choice.spec)
        paths = [choice.folder / "verified.json"]
        if choice.original_onnx:
            # The ONNX already belongs to the project. Only TensorRT adds binaries.
            paths.extend(choice.folder / "engines" / name for name in choice.spec.get("engines", ()))
        else:
            paths.extend((choice.folder / "manifest.json", choice.folder / ("model" + choice.spec["format"])))
        for path in paths:
            files[path] = _stamp(path)
    return files


@dataclass(frozen=True)
class PreparedModels:
    """Keep the run log, child bindings and runtime report from the same preparation."""

    lines: list[str]
    bindings: dict[str, Selection] | None
    runtime: dict


class Standby:
    """Keeper-owned single slot. Preparation has no access to the page link."""

    def __init__(self):
        self.worker = None

    def select(self, key, prepare):
        if self.worker and self.worker.key == key and not self.worker.stopped.is_set():
            return
        self.discard()
        worker = _Worker(key)
        self.worker = worker
        # PR_SET_PDEATHSIG follows the spawning thread on Linux. Its lifetime
        # must include every run, not just the asynchronous preparation.
        worker.thread = threading.Thread(target=worker.serve, args=(prepare,), name="omo-standby", daemon=True)
        worker.thread.start()

    def discard(self, key=None):
        worker = self.worker
        if worker and (key is None or key == worker.key):
            self.worker = None
            worker.stop()

    def take(self, key, env, *, deadline=None, cancelled=None, physical=False):
        """Join the same load before handing over sockets, off the management thread.

        Selecting a new model may be converting it. A live start must not wait
        for conversion. Keep that pending work for the next run.
        """
        worker = self.worker
        if not worker:
            return None
        if worker.key == key:
            if physical and not worker.spawned.is_set():
                return None
            while not worker.ready.is_set() and not worker.stopped.is_set():
                if deadline is None or time.monotonic() >= deadline:
                    break
                if cancelled and cancelled():
                    return None
                worker.ready.wait(.05)
            if worker.available(env):
                return worker
        self.discard()
        return None

    def close(self):
        worker = self.worker
        self.discard()
        if worker and worker.thread.is_alive():
            worker.thread.join(timeout=2)


class _Worker:
    def __init__(self, key):
        self.key = key
        self.process = None
        self.spawned = threading.Event()
        self.ready = threading.Event()
        self.stopped = threading.Event()
        self.job = None

    def serve(self, prepare):
        try:
            with prepare(self.key) as spec:
                if spec is None or self.stopped.is_set():
                    return
                self.folder, self.env, settings, clusters, guard, self.prepared = spec
                self.threads = settings.ort_threads
                self.identity = _identity(self.folder, self.prepared.bindings, ort_threads=self.threads)
                child_env = self.env.copy()
                if self.prepared.bindings is not None:
                    child_env["OMO_ACCELERATORS"] = selection_paths(self.prepared.bindings)
                channel, child = socket.socketpair()
                with channel, child:
                    self.channel = channel
                    cpus, _ = controller_cpus(settings.cpu_affinity, clusters)
                    command = [sys.executable, "-u", "-c", guard, sys.executable, "-u", "-m",
                               "omo.standby", str(self.folder), str(child.fileno())]
                    self.process = subprocess.Popen(
                        controller_command(command, cpus, clusters, prefer=settings.cpu_affinity == "auto"),
                        cwd=self.folder.parent, env=child_env, pass_fds=(child.fileno(),),
                        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    )
                    child.close()
                    if self.stopped.is_set():
                        return
                    self.spawned.set()
                    while data := channel.recv(1):
                        if data == b"R":
                            self.ready.set()
                        elif data == b"A":
                            self.ready.clear()
                            self.job.delivered.close()
                        else:
                            self.job.complete(data[0])
        except Exception as exc:
            # No automatic retry after a handoff. A later start may open cold.
            print(f"omo: controller preloading unavailable ({type(exc).__name__})", file=sys.stderr)
        finally:
            self.stop()
            if self.process is not None:
                code = self.process.wait()
                if self.job is not None and not self.job.done.is_set():
                    self.job.complete(code or 1)
            self.spawned.set()

    def stop(self):
        self.stopped.set()
        if self.process is not None and self.process.poll() is None:
            with suppress(OSError):
                self.process.kill()

    def available(self, env):
        if not self.ready.is_set() or self.stopped.is_set():
            return False
        if self.job is not None and not self.job.done.is_set():
            return False
        if self.env != env(ort_threads=self.threads):
            return False
        try:
            return self.process.poll() is None and self.identity == _identity(
                self.folder, self.prepared.bindings, ort_threads=self.threads,
            )
        except (OSError, ValueError):
            return False

    def _send(self, kind, fds):
        job = _Job(self)
        try:
            # Keep a local reference to the sockets until recvmsg has actually
            # installed them. Some Unix kernels can signal EOF on the relay
            # while the last reference is still in the rights message.
            for fd in fds[:2]:
                job.delivered.callback(os.close, os.dup(fd))
            self.job = job
            self.ready.clear()
            self.channel.sendmsg([kind], [(socket.SOL_SOCKET, socket.SCM_RIGHTS, array.array("i", fds))])
            return job
        except BaseException:
            job.delivered.close()
            raise

    def hil(self, page, channel, seconds, timeout):
        reader, writer = os.pipe()
        try:
            job = self._send(b"H", [page, channel, writer])
            self.channel.sendall(_LIMITS.pack(seconds or 0., timeout))
            job.stdout = os.fdopen(reader, encoding="utf-8", errors="replace")
            return job
        except BaseException:
            os.close(reader)
            raise
        finally:
            os.close(writer)

    @contextmanager
    def policy(self, keyboard):
        local, remote = socket.socketpair()
        with local, remote:
            reports, output = socket.socketpair()
            with reports, output:
                self._send(b"P", [remote.fileno(), output.fileno(), keyboard])
                yield local.fileno(), reports.fileno()


class _Job:
    """A single run has its own log EOF, exit status and watchdog, even on reuse."""

    def __init__(self, worker):
        self.process = worker.process
        self.pid = self.process.pid
        self.done = threading.Event()
        self.delivered = ExitStack()
        self.code = None
        self.stdout = None

    def complete(self, code):
        self.delivered.close()
        self.code = code
        self.done.set()

    def wait(self):
        self.done.wait()
        if self.stdout is not None:
            self.stdout.close()
        return self.code

    def poll(self):
        return self.code

    def send_signal(self, sig):
        if not self.done.is_set():
            self.process.send_signal(sig)

    def terminate(self):
        if not self.done.is_set():
            self.process.terminate()

    def kill(self):
        if not self.done.is_set():
            self.process.kill()


def _receive(channel):
    descriptors = array.array("i")
    tag, messages, flags, _ = channel.recvmsg(1, socket.CMSG_SPACE(3 * descriptors.itemsize))
    for level, kind, raw in messages:
        if level == socket.SOL_SOCKET and kind == socket.SCM_RIGHTS:
            descriptors.frombytes(raw)
    if flags & socket.MSG_CTRUNC or tag not in (b"H", b"P") or len(descriptors) != 3:
        for fd in descriptors:
            os.close(fd)
        raise EOFError("controller handoff lost")
    for fd in descriptors:
        os.set_inheritable(fd, False)
    return tag, descriptors


def _hil(channel, project, page, service, log):
    from botlab.inference import shared_session_pool

    from ._cli import _describe, _run_remote
    from .local import run_direct

    saved = os.dup(1)
    try:
        os.dup2(log, 1)
        os.dup2(log, 2)
        os.close(log)
        with channel.makefile("rb") as stream:
            seconds, timeout = _LIMITS.unpack(stream.read(_LIMITS.size))
        info = shared_session_pool().session_info()
        if info:
            print("omo-inference:", json.dumps(info), file=sys.stderr)
        return run_direct(project, service, page, timeout=timeout, seconds=seconds or None,
                          describe=_describe, run=_run_remote)
    except Exception as exc:
        print(f"host: {exc or type(exc).__name__}", file=sys.stderr)
        return 1
    finally:
        os.dup2(saved, 1)
        os.dup2(saved, 2)
        os.close(saved)


def _serve(folder, channel, loading):
    from .botlab_project import CompiledProject
    from .model_cache import reuse_models

    with reuse_models(folder):
        while True:
            project = CompiledProject(folder)
            if loading is not None:
                loading.control_again()
                loading = None
            channel.sendall(b"R")
            tag, (first, second, third) = _receive(channel)
            channel.sendall(b"A")
            if tag == b"H":
                code = _hil(channel, project, first, second, third)
            else:
                from .real.worker import compute_worker

                try:
                    compute_worker(folder, first, second, third, prepared=project)
                finally:
                    os.close(third)
                code = 0
            channel.sendall(bytes([code]))
            if code not in (0, 130):
                return
            # The host/policy closed this run, including its model bindings.
            # Prepare a fresh session in the same interpreter for the next one.
            del project
            # The direct bus, simulation and host hold callbacks to one
            # another. Reclaim the previous graph outside the timed loop.
            gc.collect()


if __name__ == "__main__":
    from .affinity import Loading

    loading = Loading(sys.argv[4]) if len(sys.argv) == 5 and sys.argv[3] == "--load-cpus" else None
    with socket.socket(fileno=int(sys.argv[2])) as control:
        _serve(Path(sys.argv[1]), control, loading)
