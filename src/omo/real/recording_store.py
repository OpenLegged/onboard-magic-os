"""Private board recordings. The page can name a recording, never a local path."""
from __future__ import annotations

import base64
import json
import math
import os
import re
import secrets
import shutil
import stat
from pathlib import Path

from .. import _clock as time
from .._errors import OmoError

MAX_RECORDINGS = 50
CHUNK = 192 * 1024
_ID = re.compile("[0-9a-f]{32}")
_FIELDS = ("recording_id", "project_id", "build_id", "kind", "created_at", "samples", "dropped",
           "duration_s", "hz", "status", "npz_size", "csv_size")
_FORMATS = ("npz", "csv")


def requested(request):
    value = request.get("record", False)
    if type(value) is not bool:
        raise OmoError("record must be a boolean")
    return value


def _folder(directory):
    if directory.is_symlink() or not directory.is_dir():
        raise OmoError("Recording storage is unavailable")
    return directory


def prepare(directory, device, project, build, kind):
    try:
        directory.mkdir(mode=0o700, exist_ok=True)
        if sum(bool(_ID.fullmatch(p.stem)) for p in _folder(directory).glob("*.json")) >= MAX_RECORDINGS:
            raise OmoError("Recording storage full. Download and remove an older recording first.")
        if shutil.disk_usage(directory).free < 64 * 1024 * 1024:
            raise OmoError("Not enough disk space for a new recording")
    except OSError as exc:
        raise OmoError("Recording storage is unavailable") from exc
    return dict(recording_id=secrets.token_hex(16), device_id=device, project_id=project,
                build_id=build, kind=kind, created_at=time.time())


def _open(path):
    # Never block management on a FIFO or follow a replaced file.
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
            raise OmoError("Invalid recording file")
        return os.fdopen(fd, "rb")
    except BaseException:
        os.close(fd)
        raise


def _summary(directory, key, device):
    if not isinstance(key, str) or not _ID.fullmatch(key):
        raise OmoError("Invalid recording ID")
    with _open(_folder(directory) / (key + ".json")) as meta:
        data = json.loads(meta.read(65536))
    if not isinstance(data, dict) or data.get("recording_id") != key or data.get("device_id") != device:
        raise OmoError("Unknown recording on this device")
    item = {name: data[name] for name in _FIELDS}
    if (item["kind"] not in ("policy", "calibration", "observe")
            or item["status"] not in ("ready", "partial", "error", "recording")
            or any(type(item[k]) is not int or item[k] < 0 for k in ("samples", "dropped", "npz_size", "csv_size"))
            or any(not math.isfinite(item[k]) for k in ("duration_s", "hz", "created_at"))
            or any(not isinstance(item[k], str) for k in ("project_id", "build_id"))):
        raise OmoError("Invalid recording summary")
    if isinstance(data.get("error"), str):
        item["error"] = data["error"][:256]
    # Recording processes never resume or reuse an ID. An interrupted save
    # must not appear complete or make its in-progress archive downloadable.
    if item["status"] == "recording" and isinstance(data.get("recorder_pid"), int) and data["recorder_pid"] > 0:
        try:
            os.kill(data["recorder_pid"], 0)
        except ProcessLookupError:
            item.update(status="error", error="Recording interrupted before export", npz_size=0, csv_size=0)
    return item


def _read(directory, item, request):
    key, fmt, offset = item["recording_id"], request["format"], request["offset"]
    if fmt not in _FORMATS or item["status"] not in ("ready", "partial"):
        raise OmoError("Recording is not available for download")
    size = item[fmt + "_size"]
    if type(offset) is not int or not 0 <= offset < size:
        raise OmoError("Invalid recording offset")
    with _open(directory / (key + "." + fmt)) as file:
        if os.fstat(file.fileno()).st_size != size:
            raise OmoError("Recording size changed")
        file.seek(offset)
        length = min(CHUNK, size - offset)
        part = file.read(length)
        if len(part) != length:
            raise OmoError("Incomplete recording")
    return dict(recording_id=key, format=fmt, offset=offset, size=size,
                data=base64.b64encode(part).decode("ascii"))


def handle(directory: Path, device: str, request: dict):
    fields = {"id", "op"}
    op = request["op"]
    if op != "robot.recordings":
        fields.add("recording_id")
    if op == "robot.recording.read":
        fields.update(("format", "offset"))
    if request.keys() != fields:
        raise OmoError("Invalid recording request")
    try:
        if op == "robot.recordings":
            rows = []
            if directory.exists():
                for path in _folder(directory).glob("*.json"):
                    try:
                        rows.append(_summary(directory, path.stem, device))
                    except (OmoError, ValueError, TypeError, OSError, KeyError, OverflowError):
                        continue  # A corrupt/foreign file cannot hide other sessions.
            rows.sort(key=lambda row: row["created_at"], reverse=True)
            return {"recordings": rows[:MAX_RECORDINGS]}
        key = request["recording_id"]
        item = _summary(directory, key, device)
        if op == "robot.recording.read":
            return _read(directory, item, request)
        if op != "robot.recording.delete" or item["status"] == "recording":
            raise OmoError("Cannot remove an active recording")
        for suffix in ("rows.part", "npz.part", "csv.part", "json.part", *_FORMATS, "json"):
            (directory / (key + "." + suffix)).unlink(missing_ok=True)
        return {"recording_id": key}
    except (ValueError, TypeError, OSError, KeyError, OverflowError) as exc:
        raise OmoError("Cannot access the requested recording") from exc
