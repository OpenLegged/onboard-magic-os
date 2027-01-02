"""Per-decision recording. Control ticks only enqueue immutable snapshots."""

from __future__ import annotations

import csv
import io
import json
import math
import os
import queue
import re
import shutil
import threading
import time
from array import array
from contextlib import suppress
from pathlib import Path

from ..contract import EFFORT, POSITION_PD
from .graph import describe

_QUEUE = 256
_MAX_ROWS_BYTES = 64 << 20
_MAX_CSV_BYTES = 128 << 20
_RESERVE_BYTES = 32 << 20
_UNITS = {
    "joint_pos": "rad", "joint_vel": "rad/s", "joint_effort": "N m",
    "imu_quat": "wxyz", "imu_gyro": "rad/s", "imu_acc": "m/s^2", "projected_gravity": "unit",
    "requested_at": "s", "published_at": "s", "state_stamp": "s",
    "topic_stamp": "s", "topic_received_at": "s", "age_ms": "ms", "skew_ms": "ms",
    "q_des": "rad", "dq_des": "rad/s", "kp": "N m/rad", "kd": "N m/(rad/s)",
    "tau_ff": "N m", "tau": "N m",
}


def _private(path):
    return open(path, "x+b", opener=lambda name, flags: os.open(name, flags, 0o600))


def _gravity(orientation):
    # Same as BotLab's projected_gravity_from_quaternion; no runtime import in the sender.
    w, x, y, z = orientation
    return (2 * (w * y - z * x), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z))


class _Layout:
    """Stable axes for both exports. Topic order in ROS callbacks is not a schema."""

    def __init__(self, manifest, metadata):
        self.joints = tuple(manifest.document["joints"]["canonical_order"])
        self.topics = tuple(ep["name"] for ep in describe(manifest)["endpoints"] if ep["direction"] == "read")
        corrections = manifest.corrections_for(metadata["device_id"])
        self.feedforward = manifest.feedforward_joints
        self.profile = {
            "schema": "omo.recording.v1",
            "adapter": manifest.document["adapter"], "rates": manifest.document["io"]["rates"],
            "joint_coordinates": corrections.joint_coordinates, "complete": corrections.complete,
            "calibration": {
                "joints": (corrections.joint_profile or {}).get("joints"),
                "version": (corrections.joint_profile or {}).get("version"), "imu": corrections.imu,
            },
            "clock": "receipt" if manifest.receipt_clock else "ros",
            "monotonic_fields": ["requested_at", "published_at", "topic_received_at"],
            "measurement_fields": ["state_stamp", "topic_stamp"],
            "command_fields": {name: sorted(fields) for name, fields in manifest.joint_output_fields.items()},
            "feedforward_joints": sorted(self.feedforward),
        }
        self.labels = {}
        self.slices = {}
        self.kind = metadata["kind"]

    def _start(self, state, sent, raw_action):
        self.mode = sent.mode if sent is not None else None
        if (self.mode is None) != (self.kind == "observe") or self.mode not in (None, POSITION_PD, EFFORT):
            raise ValueError("Inconsistent command mode")
        self.labels = {"step": None, "requested_at": None, "state_stamp": None}
        if sent is not None:
            self.labels.update(published_at=None, write_sequence=None)
        for name in ("joint_pos", "joint_vel", "joint_effort"):
            self.labels[name] = self.joints
        self.labels.update(imu_valid=None, imu_quat="wxyz", imu_gyro="xyz", imu_acc="xyz",
                           projected_gravity="xyz", age_ms=None, skew_ms=None,
                           topic_stamp=self.topics, topic_received_at=self.topics, topic_sequence=self.topics)
        self.sensors = {f"sensor_{i}": name for i, name in enumerate(sorted(state.measurements or {}))}
        for key, name in self.sensors.items():
            self.labels[key] = [f"{name}.{i}" for i in range(len(state.measurements[name]))]
        if self.mode == EFFORT:
            self.labels["tau"] = self.joints
        elif self.mode == POSITION_PD:
            for name in ("q_des", "dq_des", "kp", "kd", "tau_ff"):
                self.labels[name] = self.joints
        if raw_action is not None:
            self.labels["raw_action"] = range(len(raw_action))
        self.profile.update(mode=self.mode, sensors=self.sensors,
                            units={name: _UNITS[name] for name in self.labels if name in _UNITS})
        columns = []
        for key, labels in self.labels.items():
            start = len(columns)
            if labels is None:
                columns.append(key)
                self.slices[key] = start
            else:
                columns.extend(f"{key}[{label}]" for label in labels)
                self.slices[key] = slice(start, len(columns))
        header = io.StringIO()
        csv.writer(header, lineterminator="\n").writerow(columns)
        self.header = header.getvalue().encode()

    def row(self, state, sent, times, step, requested, published, sequence, raw_action):
        if not self.labels:
            self._start(state, sent, raw_action)
        joints = {j.name: j for j in state.joints}
        if joints.keys() != set(self.joints) or len(joints) != len(state.joints):
            raise ValueError("Changed joint layout")
        fields = dict(step=step, requested_at=requested, state_stamp=state.stamp)
        fields.update(joint_pos=[joints[n].position for n in self.joints],
                      joint_vel=[joints[n].velocity for n in self.joints],
                      joint_effort=[joints[n].effort for n in self.joints])
        imu = state.imu
        fields.update(imu_valid=int(imu is not None),
                      imu_quat=imu.orientation if imu else (math.nan,) * 4,
                      imu_gyro=imu.angular_velocity if imu else (math.nan,) * 3,
                      imu_acc=imu.linear_acceleration if imu else (math.nan,) * 3,
                      projected_gravity=_gravity(imu.orientation) if imu else (math.nan,) * 3)
        topics = {name: (stamp, rx, seq) for name, rx, stamp, seq in times.topics} if times else {}
        if topics.keys() - set(self.topics) or (times and times.clock != self.profile["clock"]):
            raise ValueError("Unexpected input timing")
        fields.update(age_ms=max(((times.now - v[0]) * 1000 for v in topics.values()), default=math.nan),
                      skew_ms=times.skew_ms if topics else math.nan)
        for i, key in enumerate(("topic_stamp", "topic_received_at", "topic_sequence")):
            fields[key] = [topics[n][i] if n in topics else math.nan for n in self.topics]
        if set(self.sensors.values()) != set(state.measurements or {}):
            raise ValueError("Changed sensor layout")
        for key, name in self.sensors.items():
            fields[key] = state.measurements[name]
        if sent is not None:
            fields.update(published_at=published, write_sequence=sequence)
            targets = dict(sent.targets)
            if sent.mode != self.mode or targets.keys() != joints.keys() or len(targets) != len(sent.targets):
                raise ValueError("Changed output layout")
            if sent.mode == EFFORT:
                fields["tau"] = [targets[n].tau for n in self.joints]
            else:
                for key in ("q_des", "dq_des", "kp", "kd"):
                    fields[key] = [getattr(targets[n], key) for n in self.joints]
                fields["tau_ff"] = [targets[n].tau_ff if n in self.feedforward else 0. for n in self.joints]
        if raw_action is not None:
            fields["raw_action"] = raw_action
        if fields.keys() != self.labels.keys():
            raise ValueError("Changed field layout")
        values = []
        for key, labels in self.labels.items():
            if labels is None:
                values.append(fields[key])
            elif len(fields[key]) == len(labels):
                values.extend(fields[key])
            else:
                raise ValueError("Changed vector dimension")
        return values

    def export(self, archive, spool, samples, summary):
        # Read one column group at a time from disk; no growing list of robot objects.
        import numpy as np

        matrix = np.memmap(spool, dtype="=f8", mode="r", shape=(samples, spool.tell() // (8 * samples)))
        data = {key: matrix[:, span] for key, span in self.slices.items()}
        for key in ("step", "write_sequence"):
            if key in data:
                data[key] = data[key].astype(np.int64)
        data["imu_valid"] = data["imu_valid"].astype(bool)
        metadata = json.dumps({**summary, **self.profile}, allow_nan=False, ensure_ascii=False)
        np.savez(archive, metadata_json=metadata, joint_names=np.asarray(self.joints, dtype=str),
                 topic_names=np.asarray(self.topics, dtype=str), **data)


class Recording:
    """A single producer passes immutable control snapshots, never borrowed ROS buffers."""

    def __init__(self, directory: Path, metadata: dict, manifest):
        key = metadata["recording_id"]
        if not re.fullmatch("[0-9a-f]{32}", key) or directory.is_symlink():
            raise ValueError("Invalid recording destination")
        self._base = directory / key
        if self._base.with_suffix(".json").exists():
            raise FileExistsError("Recording ID already in use")
        self._meta = metadata.copy()
        self._layout = _Layout(manifest, metadata)
        self._seen = self._samples = self._overflow = 0
        self._first = self._last = 0.
        self._closed = False
        self._limit = None
        self._queue = queue.Queue(maxsize=_QUEUE)
        self._report("recording")
        self._thread = threading.Thread(target=self._write, name="omo-recording", daemon=True)
        self._thread.start()

    def append(self, state, sent, times, *, step, requested_at, published_at, write_sequence, raw_action=None):
        if self._closed:
            return
        self._seen += 1
        if self._limit:
            return
        try:
            self._queue.put_nowait((state, sent, times, step, requested_at, published_at,
                                    write_sequence, raw_action))
        except queue.Full:
            self._overflow += 1

    def close(self):
        self._closed = True
        with suppress(queue.Full):
            self._queue.put_nowait(None)
        self._thread.join()

    def _summary(self, status, error=None):
        duration = self._last - self._first
        # Outstanding items in a live queue are not lost. Once drained or capped,
        # every missing row, including a dropped suffix, is accounted for.
        dropped = self._seen - self._samples if self._limit or status != "recording" else self._overflow
        info = dict(self._meta, status=status, samples=self._samples, dropped=dropped,
                    duration_s=duration, hz=(self._samples - 1) / duration if duration > 0 else 0.)
        if error:
            info["error"] = error
        return info

    def _report(self, status, error=None):
        info = dict(self._summary(status, error), csv_size=0, npz_size=0)
        if status in ("ready", "partial"):
            for ext in ("csv", "npz"):
                info[ext + "_size"] = self._base.with_suffix("." + ext).stat().st_size
        temp = self._base.with_suffix(".json.part")
        with _private(temp) as out:
            out.write(json.dumps(info, allow_nan=False).encode())
        temp.replace(self._base.with_suffix(".json"))

    def _write(self):
        csv_path, rows, archive = [self._base.with_suffix(f".{ext}.part") for ext in ("csv", "rows", "npz")]
        try:
            with _private(csv_path) as csv_file, _private(rows) as spool:
                self._consume(csv_file, spool)
                if not self._samples:
                    self._report("error", self._limit or "No valid samples received")
                    return
                spool.flush()
                error = self._limit or ("Recording queue overflow" if self._overflow else None)
                status = "partial" if error else "ready"
                with _private(archive) as file:
                    self._layout.export(file, spool, self._samples, self._summary(status, error))
            archive.replace(self._base.with_suffix(".npz"))
            csv_path.replace(self._base.with_suffix(".csv"))
            self._report(status, error)
        except Exception as exc:
            # A bad input or storage fault must never propagate to a live controller.
            self._limit = f"Recording failed ({type(exc).__name__})"
            with suppress(OSError):
                self._report("error", self._limit)
        finally:
            for path in (csv_path, rows, archive, self._base.with_suffix(".json.part")):
                with suppress(OSError):
                    path.unlink()

    def _consume(self, csv_file, spool):
        next_report = time.monotonic() + 1
        while not self._closed or not self._queue.empty():
            try:
                item = self._queue.get(timeout=.25)
            except queue.Empty:
                item = None
            if item is not None and not self._limit:
                values = self._layout.row(*item)
                if not self._samples:
                    csv_file.write(self._layout.header)
                line = (",".join("" if math.isnan(x) else str(x) for x in values) + "\n").encode()
                binary = array("d", values)
                if (csv_file.tell() + len(line) > _MAX_CSV_BYTES
                        or spool.tell() + len(binary) * 8 > _MAX_ROWS_BYTES):
                    self._limit = "Recording size limit reached"
                else:
                    csv_file.write(line)
                    spool.write(binary)
                    self._last = item[4]
                    if not self._samples:
                        self._first = self._last
                    self._samples += 1
            now = time.monotonic()
            if now >= next_report:
                if shutil.disk_usage(self._base.parent).free < _RESERVE_BYTES + spool.tell():
                    self._limit = "Recording storage almost full"
                self._report("recording", self._limit)
                next_report = now + 1
