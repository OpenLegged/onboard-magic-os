"""Isolated project computation. Fixed numeric control channel, independent display channel."""

from __future__ import annotations

import gc
import json
import math
import os
import queue
import select
import socket
import subprocess
import sys
import threading
from contextlib import ExitStack, contextmanager, suppress
from dataclasses import asdict, dataclass

from botlab.compat import ulp
from botlab.hil import protocol

from .. import _clock as time
from .._errors import AuthorityError
from ..affinity import controller_command
from ..botlab_project import CompiledProject
from ..contract import STOP
from . import warmup
from .keyboard import DriveKeys
from .policy import DevicePolicy
from .sender import measurement_time
from .step_wire import StepWire
from .timing import NO_EXPIRY, command_deadline, deadline_error

# This runs in the sender, which can still stop even if the policy never
# returns. It bounds a missing reply, not the age of a published target.
KEYBOARD_STALL_S = .25


@dataclass(frozen=True)
class _Session:
    """Read-only addressing. The worker has no supervisor or ROS handles."""
    target: str
    generation: int
    session: str
    ttl: float | None
    start_motion: dict | None = None

    clock = staticmethod(time.monotonic)


def _layout(manifest):
    inputs = manifest.document["io"].get("inputs") or {}
    # JSON lists preserve both the declared dimensions and the negotiated wire order.
    sizes = {spec["sensor"]: spec["size"] for spec in inputs.values() if "sensor" in spec}
    measurements = [[key, size] for key, size in sizes.items()]
    return dict(names=list(manifest.document["joints"]["canonical_order"]),
                roles=list(manifest.input_roles), measurements=measurements)


@contextmanager
def _reports(channel):
    """Do not let a slow display block control or keep one run alive into the next."""
    steps = queue.Queue(maxsize=2)
    stopped = threading.Event()
    failures = []

    def send():
        try:
            while not stopped.is_set():
                item = steps.get()
                if item is None:
                    return
                sequence, result, drive, *motion = item
                report = CompiledProject.step_telemetry(result)
                if motion and motion[0] is not None:
                    report["motion_status"] = motion[0]
                if drive is not None:
                    report["drive_keys"], report["drive_tick"] = drive
                protocol.send(channel, {"step": sequence, "report": report})
        except OSError:
            channel.close()  # The display can disconnect independently of control.
        except Exception as exc:
            channel.close()
            failures.append(exc)

    thread = threading.Thread(target=send, name="omo-policy-reports", daemon=True)
    thread.start()
    try:
        yield steps
    finally:
        stopped.set()
        with suppress(queue.Full):
            steps.put_nowait(None)  # Wake an idle reader.
        with suppress(OSError):
            channel.shutdown(socket.SHUT_RDWR)  # Interrupt a blocked send.
        thread.join(timeout=.5)
        if thread.is_alive():
            raise AuthorityError("policy report thread did not exit")
        if failures:
            raise AuthorityError("policy report failed") from failures[0]


def compute_worker(folder, fd, display_fd, keyboard_fd=None, *, prepared=None):
    """Own one session's sockets and project. The launcher owns the keyboard pipe."""
    from botlab.command_input import reset_input_state, restore_input_snapshot, set_input_snapshot
    from botlab.inference import shared_session_pool

    with ExitStack() as stack:
        if prepared is not None:
            stack.callback(reset_input_state)
            stack.callback(set_input_snapshot, ())
            stack.callback(prepared.close)
            set_input_snapshot(())  # A previous run in this process may have used the page.
        channel = stack.enter_context(socket.socket(fileno=fd))
        display = stack.enter_context(socket.socket(fileno=display_fd))
        src = stack.enter_context(channel.makefile("rb"))

        def notice(data):
            channel.sendall(json.dumps(data, allow_nan=False).encode() + b"\n")

        try:
            session = _Session(**json.loads(src.readline()))
            warm = warmup.enabled()  # An explicit opt-in; a bad value stops here.
            with DevicePolicy(folder, live=True, prepared=prepared) as policy, _reports(display) as steps:
                from .motion import apply
                project = policy.controller.project
                apply(project, policy.controller.manifest.document, session.start_motion)
                spec = policy.controller.manifest.document.get("real_motion")
                if spec and "transition" in spec:
                    from .transition import Transition
                    policy.controller.transition = Transition(spec, session.start_motion, project,
                                                             _layout(policy.controller.manifest)["names"])
                keyboard = None
                if keyboard_fd is not None:
                    keys = DriveKeys(keyboard_fd, project.session.command_plans())
                    if keys.keys or policy.controller.transition is not None:
                        keyboard = keys
                layout = _layout(policy.controller.manifest)
                wire = StepWire(mode=project.output.mode, **layout)
                pool = shared_session_pool()
                # Before ready, so the warmup is startup, never a step.
                warmed = warmup.run(pool, channel=channel) if warm else None
                gc.collect()  # finish project loading, and the warmup, before the first timed step
                ready = {"ready": True, "mode": project.output.mode, "keyboard": keyboard is not None,
                         "inference": pool.session_info(), **layout}
                if warmed is not None:
                    ready["warmup"] = warmed
                notice(ready)
                while data := src.read(wire.request_size):
                    requested, state, stamps, age = wire.unpack_request(data, session)
                    start = time.monotonic()
                    cpu = time.thread_time()
                    previous = keyboard.install(start) if keyboard is not None else None
                    try:
                        if keyboard is not None:
                            policy.motion_request = keyboard.motion
                        frame = policy._propose(session, None, None, requested_at=requested, measured=(state, stamps, age))
                    finally:
                        if previous is not None:
                            restore_input_snapshot(previous)
                    stats = dict(_worker_start=start, compute_ms=(time.monotonic() - start) * 1000,
                                 cpu_ms=(time.thread_time() - cpu) * 1000)
                    if frame is None:
                        raise AuthorityError("policy request before its control period")
                    if frame.kind == STOP:
                        notice({"end": policy.reason, **stats})
                        break
                    if (frame.target_id, frame.generation, frame.session) != (
                            session.target, session.generation, session.session):
                        raise AuthorityError("policy session mismatch")
                    result = project.last_result
                    stats.update(calls=result.calls, inference_ms=result.inference_ms,
                                 measurement_setup_ms=project.measurement_setup_ms if frame.sequence == 1 else 0.0,
                                 clipped_joints=project.output.clipped_joints)
                    channel.sendall(b"C" + wire.pack_reply(frame, stats))
                    try:
                        drive = keyboard.report(result.metrics, start) if keyboard is not None else None
                        steps.put_nowait((frame.sequence, result, drive, policy.motion_status))
                    except queue.Full:
                        pass
        except Exception as exc:
            with suppress(OSError):
                notice({"error": str(exc)})
            if prepared is not None:
                raise  # The keeper must discard a failed worker.
        else:
            if prepared is not None and policy.reason not in (None, "completed"):
                # The sender already received the terminal frame and its timings.
                raise AuthorityError(policy.reason)


@contextmanager
def _channels(folder, cpus, keyboard_fd, prefer, warm_policy):
    if warm_policy is not None:
        # These inherited endpoints are unique to this run. Closing them signals EOF
        # to the keeper's worker. Only the keeper can retire that process.
        control_fd, reports_fd = warm_policy
        with socket.socket(fileno=control_fd) as local, socket.socket(fileno=reports_fd) as reports:
            yield local, reports, None
        return
    local, remote = socket.socketpair()
    with local, remote:
        reports, output = socket.socketpair()
        fds = (remote.fileno(), output.fileno())
        if keyboard_fd is not None:
            fds += (keyboard_fd,)
        command = [sys.executable, "-m", "omo.real.live", "compute", str(folder), *map(str, fds)]
        with reports, output, subprocess.Popen(
            controller_command(command, cpus, prefer=prefer),
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            pass_fds=fds,
        ) as process:
            try:
                remote.close()
                output.close()
                yield local, reports, process
            finally:
                if process.poll() is None:
                    process.kill()


@contextmanager
def open_policy(folder, alive, guard, cpus=None, *, keyboard_fd=None, prefer=False, warm_policy=None, start_motion=None):
    """Bind the immutable session and compare joint order before taking control.

    ``prefer``: ``cpus`` are what ``auto`` found. The worker, which has no stderr of its
    own, keeps what it inherited where they are not allowed; that is said here instead."""
    with _channels(folder, cpus, keyboard_fd, prefer, warm_policy) as (local, reports, process):
        session = _Session(guard.target, guard.generation, guard.session, guard.ttl, start_motion)
        local.sendall(json.dumps(asdict(session)).encode() + b"\n")
        local.settimeout(.05)
        until = time.monotonic() + 60
        startup = bytearray()
        while alive() and time.monotonic() < until:
            try:
                data = local.recv(65536)
            except (TimeoutError, socket.timeout):
                continue
            if not data:
                break
            startup.extend(data)
            if len(startup) > protocol.MAX_FRAME_BYTES:
                raise AuthorityError("oversized policy handshake")
            if not startup.endswith(b"\n"):
                continue
            reply = json.loads(startup)
            if reply.get("ready") is not True:
                raise AuthorityError(reply.get("error", "policy unavailable"))
            layout = _layout(guard.manifest)
            if (any(reply[key] != value for key, value in layout.items())
                    or reply["mode"] not in guard.manifest.controller_modes):
                raise AuthorityError("policy and sender layouts differ")
            wire = StepWire(mode=reply["mode"], **layout)
            # The isolated worker has no stdout or stderr. Record only
            # session metadata before takeover, off the timed step path.
            if reply.get("inference"):
                print("omo-inference:", json.dumps(reply["inference"]), file=sys.stderr)
            if reply.get("warmup"):
                print("omo-warmup:", json.dumps(reply["warmup"]), file=sys.stderr)
            if process is not None and prefer and cpus:
                where = os.sched_getaffinity(process.pid)
                if set(cpus) - where:
                    print(f"omo-affinity: auto, the policy is on CPUs {sorted(where)}, "
                          f"not on all of {sorted(cpus)}", file=sys.stderr)
            local.setblocking(False)
            reports.settimeout(.05)
            link = PolicyLink(local, process, session, wire, reports)
            link.keyboard = (keyboard_fd is not None or warm_policy is not None) and reply.get("keyboard") is True
            yield link
            return
        raise AuthorityError("policy startup failed or cancelled")


class PolicyLink:
    """One outstanding step, independent of the rate at which ROS republishes targets."""

    def __init__(self, channel, process, session, wire, reports):
        self.channel, self.process = channel, process
        self.session, self.wire, self.reports = session, wire, reports
        self.requested_at = self.period_s = self.deadline = None
        self.due = 0.
        self.sequence = 0
        self.keyboard = False
        self.waiting = False
        self.buffer = bytearray()
        self.telemetry = {}
        self.end = self.log = self._last = self._report = None

    def report(self, sequence):
        """Display thread only. Never pair decisions with a different command."""
        until = time.monotonic() + .02
        try:
            while self._report is None or self._report["step"] < sequence:
                left = until - time.monotonic()
                if self.reports is None or left <= 0 or not select.select([self.reports], [], [], left)[0]:
                    return None
                self._report = protocol.receive(self.reports)
            if self._report["step"] == sequence:
                return self._report["report"]
        except (EOFError, OSError, ValueError, KeyError, TypeError):
            # A truncated stream cannot be resynchronized. Keep sending basic
            # timings, joint feedback and restoration notifications.
            self.reports = self._report = None
        return None

    def due_at(self, now):
        return not self.waiting and now + 2 * ulp(self.due) >= self.due

    def request(self, guard, measured, now, *, sampled_at=None):
        if not self.due_at(now):
            raise AuthorityError("unexpected policy request")
        if self.period_s is None:
            self.due = now
            self.period_s = 1 / guard.manifest.document["io"]["rates"]["control_hz"]
        state, _, stamps, age = measured
        self.requested_at = now
        # The ROS timestamp was read before polling the worker. Carry that
        # time into the age sent to the worker even if this loop was delayed.
        if sampled_at is not None and not guard.manifest.receipt_clock:
            age += now - sampled_at
        sampled = measurement_time(guard.manifest, stamps, age, now)
        self.deadline = math.inf
        if guard.manifest.receipt_clock:
            age = now - sampled
        if self.log is not None:
            self.log.request(now, self.due, age, None)
        if self.keyboard:
            self.deadline = now + max(KEYBOARD_STALL_S, 2 * self.period_s)
        self.channel.sendall(self.wire.pack_request(now, state, stamps, age))
        self.waiting = True
        # Preserve the nominal phase under small jitter. After a missed
        # period, issue one fresh request and skip all accumulated slots.
        self.due = (now if now >= self.due + self.period_s else self.due) + self.period_s

    def poll(self, guard):
        if not self.waiting:
            return None
        now = guard.clock()
        if now >= self.deadline:
            raise AuthorityError(deadline_error("keyboard policy stalled", self.requested_at, now, self.deadline))
        reply = self._read_reply()
        if reply is None:
            return None
        self.waiting = False
        frame, stats = reply
        start = stats.get("_worker_start")
        if frame is None:
            self.end = stats.get("end")
            if self.log is not None:
                state = "error" if "error" in stats else "completed" if self.end == "completed" else "stopped"
                self.log.current.response(guard.clock(), start, stats, state)
            if not self.end:
                raise AuthorityError(stats.get("error", "invalid policy response"))
            return None
        if frame.sequence != self.sequence + 1 or frame.expires_at > command_deadline(guard.clock(), guard.ttl):
            raise AuthorityError("invalid policy sequence or deadline")
        self.sequence = frame.sequence
        clipped = stats.pop("clipped_joints", ())
        if self.log is not None:
            row = self.log.current
            row.response(guard.clock(), start, stats, "received")
            if clipped:
                self.log.record_clips(clipped)
            if frame.expires_at != NO_EXPIRY:
                row.budget_ms = (frame.expires_at - self.requested_at) * 1000
            self.log.ready = row
        stats.pop("_worker_start")
        stats.pop("cpu_ms")
        if self._last is not None and start > self._last:
            stats["hz"] = 1 / (start - self._last)
        self._last = start
        self.telemetry = stats
        return frame

    def _read_reply(self):
        try:
            data = self.channel.recv(65536)
        except BlockingIOError:
            if self.process is not None and self.process.poll() is not None:
                raise AuthorityError("policy exited") from None
            return None
        if not data:
            raise AuthorityError("policy disconnected")
        buf = self.buffer
        buf.extend(data)
        if len(buf) > protocol.MAX_FRAME_BYTES:
            raise AuthorityError("policy response exceeds the gateway frame size")
        if buf.startswith(b"C"):
            if len(buf) < 1 + self.wire.reply_size:
                return None
            reply = self.wire.unpack_reply(memoryview(buf)[1:], self.session)
        elif buf.startswith(b"{"):
            if not buf.endswith(b"\n"):
                return None
            reply = None, json.loads(buf)
        else:
            raise AuthorityError("unknown policy response")
        buf.clear()
        return reply

    def capture_pending(self, clock):
        """After shutdown only. Never apply the result or count cleanup time as latency."""
        if self.waiting and self.log is not None:
            while True:
                size = len(self.buffer)
                reply = self._read_reply()
                if reply is not None:
                    _, stats = reply
                    self.log.current.response(clock(), stats.get("_worker_start"), stats, "unconsumed")
                    return
                if len(self.buffer) == size:
                    return
