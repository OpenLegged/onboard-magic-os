"""Board-only live sessions. Observation never opens a command port.

The browser chooses an immutable deployment, never supplies actuator targets.
Only the sender owns the ROS port. Policy inference has its own process and
the bounded telemetry queue can lose display frames without blocking control.
"""

from __future__ import annotations

import gc
import json
import os
import queue
import secrets
import select
import signal
import sys
import threading
from contextlib import ExitStack, suppress
from dataclasses import asdict, dataclass
from pathlib import Path

from botlab.compat import SLOTS

from .. import _clock as time
from .._errors import AuthorityError
from ..adapter import load_manifest
from ..contract import CONTROL, EFFORT, POSITION_PD, CommandFrame, RobotState
from ..wire import robot_sample
from .control_log import ControlLog
from .freshness import Freshness, InputTimes
from .monitor import PULSE, USER_STOP
from .ros_port import RosPort, require_output
from .samples import LiveSample
from .sender import Sender
from .supervisor import MotionConsent, Supervisor
from .timing import StartupTiming
from .worker import compute_worker, open_policy


def packet(state, calibrated=True, warnings=(), available=True, joint_coordinates=None):
    return {
        "time": state.stamp, "calibrated": calibrated, "warnings": warnings, "available": available,
        "joint_coordinates": joint_coordinates or ("calibrated" if calibrated else "sensor"),
        "joints": {j.name: {"position": j.position, "velocity": j.velocity, "effort": j.effort}
                   for j in state.joints},
        "imu": asdict(state.imu) if state.imu is not None else None,
        **({"measurements": state.measurements} if state.measurements else {}),
    }


def shadow(frame, manifest, elapsed, period):
    targets = {}
    feedforward = manifest.feedforward_joints
    for name, value in frame.targets:
        if frame.mode == EFFORT:
            targets[name] = {"effort": value.tau}
        else:
            targets[name] = {
                "position": value.q_des, "velocity": value.dq_des, "kp": value.kp, "kd": value.kd,
                "effort": value.tau_ff if name in feedforward else 0,
                "min": value.tau_min, "max": value.tau_max,
            }
    return {"mode": frame.mode, "time": elapsed, "period": period, "targets": targets}


def _encode(obj):
    return json.dumps(obj, allow_nan=False, separators=(",", ":"))


class Lease:
    """A closed parent pipe cancels immediately, a frozen web page expires."""

    def __init__(self, fd=0):
        self.cancelled = False
        self.user_stop = False
        self.deadline = time.monotonic() + 1.5
        self._last = None
        self.fd = fd
        os.set_blocking(fd, False)

    def cancel(self, *_):
        self.cancelled = True

    def __call__(self):
        # Handoff may outlast a lease. Drain to EOF or EAGAIN; never refresh
        # the deadline from the time at which a queued pulse was read.
        while not self.cancelled:
            try:
                data = os.read(self.fd, 4096)
            except BlockingIOError:
                break
            if not data or len(data) % PULSE.size:
                self.cancelled = True
                break
            now = time.monotonic()
            for index, (stamp,) in enumerate(PULSE.iter_unpack(data)):
                if stamp == USER_STOP:
                    self.user_stop = (self._last is not None and now < self.deadline
                                      and (index + 1) * PULSE.size == len(data))
                    self.cancelled = True
                    break
                if not (0 <= stamp <= now and stamp < self.deadline
                        and (self._last is None or stamp >= self._last)):
                    self.cancelled = True
                    break
                self._last = stamp
                self.deadline = stamp + 1.5
        if time.monotonic() >= self.deadline:
            self.cancelled = True
        return not self.cancelled

    def check(self):
        if not self() or self._last is None:
            raise AuthorityError("start cancelled during handoff")


@dataclass(frozen=True, **SLOTS)
class _Display:
    """Immutable references only. Building browser dictionaries belongs to the display thread."""

    state: RobotState
    sent: CommandFrame
    elapsed: float
    period_s: float
    reference: CommandFrame | None
    sequence: int
    stats: dict | None
    first: bool
    times: InputTimes | None = None

    def render(self, manifest, report):
        corrections = manifest.corrections_for(self.state.target_id)
        sample = packet(self.state, calibrated=corrections.complete, joint_coordinates=corrections.joint_coordinates)
        sample["command"] = shadow(self.sent, manifest, self.elapsed, self.period_s)
        if self.reference is not None:
            for name, value in self.reference.targets:
                sample["command"]["targets"][name]["reference"] = value.q_des
        if report is not None:
            telemetry = {**report, **self.stats}
            if not self.first:
                telemetry.pop("sceneEvents", None)
            sample["telemetry"] = telemetry
        return sample


_RESTORING = object()


def _send_loop(guard, port, alive, display, policy=None, sine=None, log=None, recorder=None):
    sender = None

    def publish(frame):
        nonlocal before, after
        before = guard.clock()
        ok = port.send(frame)
        after = guard.clock()
        return ok

    def read(recording, stamp):
        if log is not None:
            start = guard.clock()
        if isinstance(recording, LiveSample):
            measured = recording.cache.measured(recording, stamp, guard.clock())
        else:
            measured = sender.read_sample(recording, stamp, sampled_at=started)
        if log is not None:
            log.mapped(start, guard.clock(), new_request=stream is not None)
        return measured

    before = after = None
    stream = None
    requested_state = requested_times = queued_view = None
    queued_record = None

    def on_written(sent, published_at):
        state, sequence, telemetry, reference, times = queued_view
        if recorder is not None:
            step, requested_at, action = queued_record
            recorder.append(state, sent, times, step=step, requested_at=requested_at,
                            published_at=published_at, write_sequence=stream.first, raw_action=action)
        elapsed = sine.elapsed if sine is not None else published_at - guard.first_control_at
        display(_Display(state, sent, elapsed, sender.period_s, reference, sequence, telemetry, True, times))

    def stop(frame):
        if not guard.manifest.lifecycle.damping:
            with suppress(Exception):
                display(_RESTORING)
        return port.stop(frame)

    failure = None
    last_view = None
    last_step = 0
    last_view_time = 0.

    def wait(wake):
        if stream is not None:
            # Poll the lease and asynchronous writer even with no watchdog.
            poll = .05 if guard.health_s is None else min(.05, guard.health_s * .5)
            wake = min(wake, guard.clock() + poll, alive.deadline)
        deadline = guard.output_deadline
        if stream is None and deadline is not None:
            wake = min(wake, deadline)
        if policy is not None and policy.waiting:
            # A reply can arrive between writes. Decode it promptly without
            # advancing the ROS slot or renewing the currently active deadline.
            delay = min(wake, policy.deadline) - guard.clock()
            if delay > 0:
                select.select([policy.channel], [], [], delay)
        else:
            delay = wake - guard.clock()
            if delay > 0:
                time.sleep(delay)

    def finish(reason, *, normal):
        if stream is not None and (issue := stream.close()):
            raise AuthorityError(issue)
        if normal and guard.manifest.lifecycle.damping:
            # Damping reads joints only. A final unmatched IMU must not
            # roll health back to a pair from before the native session.
            guard.tick(port.damping_health() if stream is not None else port.sample()[0])
            if guard.phase in ("armed", "active"):
                with suppress(Exception):
                    display(_RESTORING)
                guard.finish_damping(reason, port.damp, port.detach_writer)
        else:
            guard._request_stop(reason)

    def settle():
        if stream is not None:
            stream.close()
        if guard.phase in ("armed", "active"):
            guard.tick()
            if guard.phase in ("armed", "active"):
                guard._request_stop(str(failure) if failure is not None else "sender interrupted")
        if guard.phase == "stopping" and not guard.stop_sent:
            if sender is not None:
                sender.tick()
            elif not guard.manifest.lifecycle.damping:
                # Setup failed after takeover, before the first write.
                guard.finish_commands(guard.pending, port.detach_writer)

    try:
        port.enable(guard)
        sender = Sender(guard, send_checked=publish if log is not None or recorder is not None else port.send, stop=stop)
        if policy is not None:
            policy.log = log
        if policy is not None or sine is not None:
            mode = POSITION_PD if sine is not None else policy.wire.mode
            stream = sender.delegate(port, mode, alive, log, per_write=sine is not None,
                                     duration_s=sine.duration_s if sine is not None else None)
        if stream is not None:
            stream.on_written = on_written
        while guard.phase in ("armed", "active"):
            # Observe physical takeover even on the final tick. Neither a
            # page cancellation nor a policy exception may use older health.
            if stream is not None:
                stream.collect()
                # A synchronous source needs the actual first-write time before
                # sampling again. Let the native slot pace it, never a second timer.
                if sine is not None and stream.pending is not None and alive():
                    stream.collect(wait=True)
            started = guard.clock()
            snapshot = stream is None or sine is not None or policy.due_at(started)
            if snapshot:
                health, recording, stamp = port.sample()
                times = getattr(port, "input_times", None)
                if log is not None:
                    log.sample(started, guard.clock(), new_request=stream is not None)
            else:
                health = port.stream_health()
            guard.tick(health)
            if guard.phase not in ("armed", "active"):
                break
            if not alive():
                finish("requested", normal=getattr(alive, "user_stop", False) is True)
                break
            if stream is not None:
                stream.heartbeat()
            measured = None
            if sine is not None:
                measured = read(recording, stamp)
                requested_state, _, _, age = measured
                requested_times = times
                due = sender.next_due
                if stream is not None and sine.requested_at is not None:
                    due = sine.requested_at + sender.period_s
                frame = sine.tick(guard, requested_state)
                if frame is not None and log is not None:
                    log.sine_result(sine.requested_at, guard.clock(), due, age, frame.expires_at)
                    if times is not None:
                        log.current.skew_ms = times.skew_ms
                end = "completed" if frame is None else None
            else:
                frame = policy.poll(guard)
                now = guard.clock()
                if (snapshot and frame is None and not policy.end and last_step == policy.sequence
                        and policy.due_at(now)):
                    # The same mapped snapshot goes to both the worker and this write.
                    measured = read(recording, stamp)
                    policy.request(guard, measured, now, sampled_at=started)
                    requested_times = times
                    if log is not None and times is not None:
                        log.current.skew_ms = times.skew_ms
                    if stream is not None or recorder is not None:
                        # Preserve the actual policy input, not the later send-time snapshot.
                        # The native receiver tracks live health and header fields.
                        requested_state = measured[0]
                end = policy.end
            if end and end != "completed":
                finish(end, normal=False)
                break
            if stream is not None and (frame is not None or end == "completed"):
                # Only the next ready target or natural completion needs the
                # previous receipt. Cancellation and errors stop immediately.
                stream.collect(wait=True)
            if not alive():
                finish("requested", normal=getattr(alive, "user_stop", False) is True)
                break
            if end == "completed":
                finish("completed", normal=True)
                break
            source = sine if sine is not None else policy
            if stream is not None:
                if frame is not None:
                    command = sender.limit(frame, requested_state)
                    guard.submit(command, requested_at=source.requested_at)
                    last_step = policy.sequence if policy is not None else 0
                    queued_view = (requested_state, last_step, policy.telemetry if policy else None,
                                   frame if sine is not None else None, requested_times)
                    if recorder is not None:
                        # The receipt can race with the next request. Freeze this decision now.
                        queued_record = (frame.sequence, source.requested_at, policy.raw_action if policy else None)
                    port.send(command)
                if policy is not None:
                    wait(policy.deadline if policy.waiting else policy.due)
                continue
            if policy is not None:
                if frame is None and policy.waiting and (
                    guard.sent_sequence is None or sender.period_s == policy.period_s
                ):
                    # At equal rates the only slot belongs to the new control.
                    # Recheck the lease and read fresh sensors on wakeup.
                    wait(guard.clock() + sender.period_s)
                    continue
                if measured is None:
                    measured = read(recording, stamp)
            if log is not None:
                prepare = guard.clock()
            sent = sender.tick(health, recording=recording, stamp=stamp, frame=frame, sample=measured,
                               requested_at=source.requested_at if frame is not None else None)
            if log is not None and sent and sent.kind == CONTROL:
                log.active = row = log.ready
                row.wrote(sent.sequence, before, after, guard.output_deadline)
                row.max_prepare_ms = max(row.max_prepare_ms or 0., (before - prepare) * 1000)
            if guard.phase not in ("armed", "active"):
                break
            if sent and sent.kind == CONTROL:
                if recorder is not None and (policy is None or policy.sequence != last_step):
                    recorder.append(requested_state, sent, requested_times,
                                    step=policy.sequence if policy else sent.sequence,
                                    requested_at=source.requested_at, published_at=after,
                                    write_sequence=sent.sequence, raw_action=policy.raw_action if policy else None)
                elapsed = sine.elapsed if sine is not None else guard.clock() - guard.first_control_at
                # A retransmission can have a different drive envelope. Keep actual changes,
                # every new decision, and regular measurements even on slow policies.
                if (policy is None or last_step != policy.sequence or elapsed - last_view_time >= 1 / 30
                        or sent.targets != last_view):
                    first = policy is not None and last_step != policy.sequence
                    last_step = policy.sequence if policy else 0
                    last_view, last_view_time = sent.targets, elapsed
                    display(_Display(measured[0], sent, elapsed, sender.period_s,
                                     frame if sine else None, last_step,
                                     policy.telemetry if policy else None, first, times))
            wake = sender.next_due
            if policy is not None and not policy.waiting and last_step == policy.sequence:
                wake = min(wake, policy.due)
            wait(wake)
    except Exception as exc:
        failure = exc
    finally:
        try:
            settle()
        except Exception as cleanup:
            if failure is not None and not str(cleanup).startswith(str(failure)):
                raise AuthorityError(f"{failure}. Stop failed: {cleanup}") from cleanup
            raise
        finally:
            if policy is not None and log is not None:
                with suppress(Exception):
                    policy.capture_pending(guard.clock)
    if failure is not None:
        raise failure
    if not guard.released or guard.reason not in ("completed", "requested"):
        raise AuthorityError(guard.reason or "stop or on_stop unconfirmed")


def _prepare(folder, manifest, device, options):
    from .sine import Sine

    if manifest is None:
        manifest = load_manifest(folder)
    manifest = require_output(manifest, device, calibration="calibration" in options)
    if options.get("confirm_motion") is not True or "checks" in options:
        raise AuthorityError("motion confirmation required")
    consent = MotionConsent(device, options["generation"])
    protection = manifest.document["protection"]
    watchdog = protection.get("sender_watchdog") or {}
    guard = Supervisor(manifest, device, options["generation"], secrets.token_hex(16),
                       ttl_s=watchdog.get("ttl_s"), health_s=watchdog.get("health_s"),
                       confirmation_s=manifest.lifecycle.command_timeout_s)
    sine = Sine(manifest, options["calibration"]) if "calibration" in options else None
    return manifest, guard, consent, sine


def _open_recording(stack, folder, metadata, manifest):
    """Arm storage before takeover. Drain the writer after releasing all hardware."""
    if metadata is None:
        return None
    from .recording import Recording

    # The verified workspace and recording storage are siblings under runs/.
    directory = Path(folder).parent / "recordings"
    recorder = Recording(directory, dict(metadata, recorder_pid=os.getpid()), manifest)

    def finish():
        try:
            recorder.close()
        except Exception as exc:
            # Never replace the actual lifecycle result with an archive error.
            print("omo-recording: " + type(exc).__name__, flush=True)

    stack.callback(finish)
    return recorder


def _drive(folder, manifest, device, options, alive, log=None):
    startup = StartupTiming(options)

    def report_startup():
        if log is not None:
            # Diagnostics must never mask a control failure or prevent the stop report.
            with suppress(Exception):
                print("omo-startup: " + _encode(startup.report(log.first)), flush=True)

    try:
        with startup.phase("manifest"):
            manifest, guard, consent, sine = _prepare(folder, manifest, device, options)
    except BaseException:
        report_startup()
        raise

    updates = queue.Queue(maxsize=2)

    def show():
        freshness = Freshness()
        while True:
            entry = updates.get()
            if entry is None:
                return
            item, row = entry
            try:
                if item is _RESTORING:
                    print("omo-restoring", flush=True)
                    continue
                report = None
                if item.sequence:
                    report = policy.report(item.sequence)
                    if report is None:
                        if row is not None:
                            row.display_drops += 1
                        report = {"metrics": {}, "readback": {}}
                pack = time.monotonic()
                sample = item.render(manifest, report)
                if item.times is not None:
                    sample["freshness"] = freshness.report(item.times)
                start = time.monotonic()
                if row is not None:
                    row.max_pack_ms = max(row.max_pack_ms or 0., (start - pack) * 1000)
                line = robot_sample.line(sample)
                encoded = time.monotonic()
                print(line, flush=True)
                if row is not None:
                    row.max_pipe_ms = max(row.max_pipe_ms or 0., (time.monotonic() - encoded) * 1000)
                    row.max_json_ms = max(row.max_json_ms or 0., (encoded - start) * 1000)
            except (EOFError, OSError):
                return

    def display(item):
        row = log.active if log is not None and item is not _RESTORING else None
        if item is _RESTORING and updates.full():
            with suppress(queue.Empty):
                updates.get_nowait()
        try:
            updates.put_nowait((item, row))
        except queue.Full:
            if row is not None:
                row.display_drops += 1

    monitor = threading.Thread(target=show, daemon=True)
    monitor.start()
    port = None
    try:
        with ExitStack() as stack:
            metadata = options.get("recording")
            if metadata and sine is not None:
                metadata = dict(metadata, excitation=options["calibration"])
            recorder = _open_recording(stack, folder, metadata, manifest)
            policy = None
            if sine is None:
                with startup.phase("policy"):
                    kwargs = {key: options[key] for key in ("keyboard_fd", "warm_policy") if key in options}
                    if recorder is not None:
                        kwargs["record"] = True
                    policy = stack.enter_context(
                        open_policy(folder, alive, guard, options.get("policy_cpus"),
                                     prefer=options.get("policy_prefer") is True, **kwargs))
            with startup.phase("ros"):
                port = stack.enter_context(RosPort(manifest, device, output=True))
            with startup.phase("gc"):
                gc.collect()

            def inspect():
                with startup.phase("inspect"):
                    return port.inspect_health()

            with startup.phase("handoff"):
                guard.acquire_and_arm(inspect, consent, check=alive.check, startup=startup)
            try:
                _send_loop(guard, port, alive, display, policy, sine, log, recorder)
            except Exception:
                if guard.first_control_at is None and not guard.cancelled_before_control:
                    startup.failed = "first_publish"
                raise
    finally:
        if monitor.is_alive():
            try:
                updates.put(None, timeout=.1)
                monitor.join(.2)
            except queue.Full:
                pass
        report_startup()
        if log is not None:
            try:
                summary = log.save(guard.generation)
            except Exception as error:
                summary = {"save_error": type(error).__name__}
            if summary:
                print("omo-timing: " + _encode(summary), flush=True)
        result = {"stop_confirmed": guard.stop_confirmed, "released": guard.released,
                  "lifecycle": guard.lifecycle_report()}
        if guard.released and not manifest.lifecycle.damping:
            result["on_stop_completed"] = True
        if port is not None and not guard.released and guard.sent_sequence is None:
            result["control_output"] = "unconfirmed" if port.publish_attempted else "not_attempted"
        if guard.damping_sent:
            result["damping_sent"] = True
        if guard.cancelled_before_control:
            result["cancelled_before_control"] = True
        print("omo-result: " + _encode(result), flush=True)


def main(args):
    if args[0] == "compute":
        compute_worker(Path(args[1]), *map(int, args[2:]))
        return
    folder, device = Path(args[1]), args[2]
    alive = Lease()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, alive.cancel)
    if args[0] == "observe":
        manifest = load_manifest(folder)
        freshness = Freshness()
        with ExitStack() as stack:
            metadata = json.loads(args[3]) if len(args) > 3 else None
            recorder = _open_recording(stack, folder, metadata, manifest)
            port = stack.enter_context(RosPort(manifest, device))
            rates = manifest.document["io"]["rates"] or {}
            period = 1 / max(30, rates.get("control_hz") or 30) if recorder else 1 / 30
            next_view = time.monotonic()
            step = 0
            while alive():
                started = time.monotonic()
                read = port.read()
                now = time.monotonic()
                if recorder is not None and read.available:
                    step += 1
                    recorder.append(read.state, None, port.input_times, step=step,
                                    requested_at=now, published_at=None, write_sequence=None)
                if recorder is None or now >= next_view:
                    sample = packet(read.state, read.calibrated, read.warnings, read.available, read.joint_coordinates)
                    if port.input_times is not None:
                        sample["freshness"] = freshness.report(port.input_times)
                    sample["_observed"] = now
                    print(robot_sample.line(sample), flush=True)
                    # Preserve the display cadence even when e.g. 50 Hz does not divide by 30.
                    next_view = max(next_view + 1 / 30, now)
                time.sleep(max(0., started + period - time.monotonic()) if recorder else period)
    elif args[0] == "drive":
        _drive(folder, None, device, json.loads(args[3]), alive, log=ControlLog())


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    except Exception as exc:
        print("host: " + " ".join(str(exc).splitlines()), flush=True)
        sys.exit(1)
