"""One read-only telemetry stream scoped to a paired browser and build."""

from __future__ import annotations

import json
import os
import struct
import subprocess
import sys
import threading
from contextlib import suppress
from pathlib import Path

from .. import _clock as time
from .._errors import OmoError
from ..adapter import load_manifest
from ..wire import robot_sample
from .ros_port import require_output, ros_command

# An atomic pipe write on the board. Both processes use the same monotonic clock.
PULSE = struct.Struct("!d")
# Monotonic heartbeat times are nonnegative. EOF alone never means a user stop.
USER_STOP = -1.0


def command(folder, device, options=None, *, recording=None):
    args = [sys.executable, "-u", "-m", "omo.real.live",
            "observe" if options is None else "drive", str(folder), device]
    if options is not None:
        args.append(json.dumps({**options, "launch_at": time.monotonic()}, allow_nan=False))
    elif recording is not None:
        args.append(json.dumps(recording, allow_nan=False))
    return ros_command(args)


def heartbeat(process, *, user_stop=False):
    if process.stdin and not process.stdin.closed:
        with suppress(OSError, ValueError):
            os.set_blocking(process.stdin.fileno(), False)
            os.write(process.stdin.fileno(), PULSE.pack(USER_STOP if user_stop else time.monotonic()))


def _eligibility(manifest, device, *, calibration):
    try:
        require_output(manifest, device, calibration=calibration)
    except (OmoError, KeyError, ValueError, TypeError) as exc:
        return "unsupported", str(exc) or "Incomplete device profile"
    return "ready", None


class Monitor:
    def __init__(self, workspace, device, selection, stream, connection, publish, env, publish_frame, *, recording=None):
        self.workspace = workspace
        self.selection, self.stream, self.connection = selection, stream, connection
        self._publish, self._publish_frame = publish, publish_frame
        self.last = self.last_joint = None
        self.closed = False
        folder = Path(workspace.name)
        # Retain the verified profile for both preflight checks on this exact
        # build. The observer's temporary directory can disappear on exit.
        self.manifest = manifest = load_manifest(folder)
        self.imu_required = "imu" in manifest.input_roles
        # Existing BotLab clients use driver_stop for the non-damping mode.
        self.stop_mode = "damping" if manifest.lifecycle and manifest.lifecycle.damping else "driver_stop"
        self.motion, self.blocked = _eligibility(manifest, device, calibration=False)
        self.calibration_motion, self.calibration_blocked = _eligibility(manifest, device, calibration=True)
        corrections = manifest.corrections_for(device)
        self.calibration_coordinates = corrections.joint_coordinates
        self.calibration_version = (corrections.joint_profile or {}).get("version")
        self.recording = recording
        args = command(folder, device, recording=recording) if recording else command(folder, device)
        self.process = subprocess.Popen(args, cwd=folder.parent,
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, errors="replace", env=env)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        error = "ROS observation ended"
        try:
            for line in self.process.stdout:
                if self.closed:
                    break
                if line.startswith(robot_sample.PREFIX):
                    # The head carries every field read here; the positions are read off the values.
                    body = robot_sample.body(line)
                    sample, at = robot_sample.head(body)
                    # A backed-up stdout pipe cannot turn an old observation into a fresh one.
                    observed = sample.pop("_observed", None)
                    ready = (sample.get("available", True) is True and sample.get("joints")
                             and type(observed) in (float, int) and 0 <= observed <= time.monotonic())
                    calibrated = sample.get("calibrated") is True
                    coordinates = sample.get("joint_coordinates", "calibrated" if calibrated else "sensor")
                    same_coordinates = coordinates == self.calibration_coordinates
                    # Keep the timestamp and positions from the same read-only sample.
                    joints = sample.get("joints")
                    if ready and same_coordinates:
                        self.last_joint = observed, robot_sample.positions(body, joints, at)
                    else:
                        self.last_joint = None
                    if not self.imu_required:
                        sample["imu_required"] = False
                    complete = not self.imu_required or sample.get("imu") is not None
                    self.last = observed if ready and calibrated and complete else None
                    self._publish_frame(self.connection, robot_sample.frame(
                        self.stream, robot_sample.replace_head(body, sample)))
                elif line.strip():
                    error = line.strip()[:1024]
        finally:
            self.last = self.last_joint = None
            self.process.wait()
            self.workspace.cleanup()
            if not self.closed:
                self._publish(self.connection, "robot.error", stream=self.stream, error=error)

    def close(self):
        self.closed = True
        self.process.stdin.close()
        try:
            # A recording is finalized only after the read-only ROS port closes.
            self.process.wait(timeout=6. if self.recording else .4)
        except subprocess.TimeoutExpired:
            self.process.kill()  # reader only, owns no output or controller handoff
        self.thread.join(timeout=1)
