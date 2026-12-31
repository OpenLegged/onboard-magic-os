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
    projects.list/load      HIL project inventory and explicit build selection
    projects.stage/commit/cancel, blob.put   the shared HIL artifact protocol
    projects.remove         remove one inactive controller build
    robot.probe             bounded, read-only ROS discovery and draft I/O checks
    robot.observe/close     attach/detach a read-only ROS monitor on a paired device
    robot.model[.read]      model inventory and file chunks for that observation
    robot.alive             renew this browser's live session
    robot.input             replace the running policy's driving-key snapshot
    ros.topics              list the active ROS graph's topics without writing to it
    start                   simulation by default, real only from a verified live session
    ownership.approve       confirm a pending handoff review, without starting a run
    reset                   reset the current HIL controller and scene in place
    stop                    end the run: interrupt, then terminate, then kill
    log                     what the run printed, from a line on
    system.stage/put/install   replace the installed OMO itself, see omo.upgrade

The on-disk run record outlives the link. A real session requires continuing
heartbeats from its original paired browser. Reconnecting cannot resume it.

Nothing here knows about a specific robot, and nothing here needs ROS 2: the
keeper sits on the stream's side of any bus.
"""

from __future__ import annotations

import base64
import io
import json
import os
import platform
import queue
import re
import signal
import subprocess
import sys
import tarfile
import tempfile
import threading
import zlib
from collections import OrderedDict, deque
from collections.abc import Callable, Iterable
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager, suppress
from dataclasses import asdict
from functools import partial
from importlib import metadata
from pathlib import Path

from botlab.hil.protocol import MAX_CHUNK_BYTES, HilError

from . import __version__, authority, control_loop, plan_contract, standby, terminal
from . import _clock as time
from ._errors import AuthorityError, OmoError
from .acceleration.auto import TIMEOUT, bundle_bindings, converts, prepare_project, project_backend
from .acceleration.runtime import selection_paths
from .adapter.manifest import DEFAULT_ORT_THREADS, MANIFEST_PATH, ProjectSettings, project_settings
from .affinity import controller_command, controller_cpus, loading_cpus, placement
from .bus import MANAGE_EVENT, MANAGE_REPLY, MANAGE_REQUEST
from .hil import timing as hil_timing
from .hil.archive_index import ArchiveIndex, materialize_blob
from .hil.store import (
    MAX_CONTROLLER_FILES,
    UPLOAD_OPS,
    ControllerStore,
    dispatch_upload,
)
from .ownership_approval import ApprovalRequired, PendingApproval, require_approved
from .wire import robot_sample

#: The topic a request travels on, and the two the device answers on.
REQUEST = MANAGE_REQUEST
REPLY = MANAGE_REPLY
EVENT = MANAGE_EVENT
#: What a paired service with a simulation endpoint declares in ``status``:
#: a run's page link is handed to the controller process whole — socket, record
#: keys and counts — and the controller answers the page itself, with nothing
#: of a control period forwarded through the service. A page that requires it
#: refuses an OMO without it instead of running on a forwarding path.
DIRECT_LINK = {"version": 1}

#: One deployment chunk as it travels (1 MiB). Older clients cap to their own
#: chunk limit; newer clients transfer 4x fewer chunks and ACKs over LAN/USB.
CHUNK = 1024 * 1024
#: A chunk may travel as one gzip member instead (``blob.put`` with ``encoding``
#: ``"gzip"``, which ``status`` offers as ``gzipUpload``). What the member may
#: add to a chunk that did not compress — its header and trailer, and the
#: headers of the blocks deflate stores such data in — so that no chunk is
#: refused for its encoding that its raw form takes. What it holds is bounded
#: by the chunk limit itself, never by what the member says.
GZIP_OVERHEAD = 1024
#: Upload limit for OMO system upgrades only.
MAX_ARCHIVE = 512 * 1024 * 1024
MAX_FILES = MAX_CONTROLLER_FILES
MAX_PATH = 255
#: The run's last lines, kept in memory for a page that asks; the whole of it
#: is in a file beside the run's record.
KEPT_LINES = 200
#: Runs kept on disk, a record and a log each; the oldest go first.
KEPT_RUNS = 20
#: At most MAX_FILES checked ranges per build. No file contents are retained.
KEPT_ARCHIVES = 4
HIL_LOG_INTERVAL = 5.0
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


if sys.version_info >= (3, 10):
    _Workspace = partial(tempfile.TemporaryDirectory, ignore_cleanup_errors=True)
else:
    class _Workspace(tempfile.TemporaryDirectory):
        """A failed cleanup must not hide the controller's handoff outcome."""

        def cleanup(self) -> None:
            with suppress(OSError):
                super().cleanup()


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
    built it or when. The archive is a blob. The HIL manifest identifies its build."""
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
    return _read_archive(io.BytesIO(data), where)


def _extract_member(archive: tarfile.TarFile, member: tarfile.TarInfo, where: Path) -> None:
    """Copy one regular file whose project-relative path and size have been checked."""
    source = archive.extractfile(member)
    if source is None:
        raise Refused(f"{member.name} has no content")
    target = where / member.name
    target.parent.mkdir(parents=True, exist_ok=True)
    left = member.size
    with source, open(target, "wb") as out:
        while left > 0:
            piece = source.read(min(CHUNK, left))
            if not piece:
                raise Refused(f"{member.name} is shorter than it says it is")
            out.write(piece)
            left -= len(piece)
    os.chmod(target, 0o644)


def _extract_profile(
    where: Path,
    members: dict,
    copy_member: Callable[[str], None],
    assets: dict[str, tuple[Path, int]] | None = None,
) -> None:
    """Resolve only the device profile's inputs, independent of archive order."""
    from .adapter.manifest import read_yaml

    def stage(name: str) -> bool:
        if name in members:
            copy_member(name)
        elif assets and name in assets:
            blob_path, size = assets[name]
            materialize_blob(blob_path, where / name, size)
        else:
            return False
        return True

    if not stage(MANIFEST_PATH.as_posix()):
        return
    document = read_yaml(where / MANIFEST_PATH)
    if not isinstance(document, dict) or "io" not in document:
        return
    from .adapter.project import ROBOT_METADATA, needs_model, robot_metadata, robot_paths

    # Neither inspection path runs the deployed controller.
    declaration = ROBOT_METADATA
    if not stage(ROBOT_METADATA):
        declaration = "controller.py"
        stage(declaration)
    stage("config/runtime.yaml")
    model, preset, _ = robot_paths(where)
    for name in {model, preset} - {declaration, "config/runtime.yaml", MANIFEST_PATH.as_posix()}:
        stage(name)

    if (where / model).is_file() and (where / preset).is_file():
        from botlab._errors import BotLabError
        from botlab._mjcf import mjcf_dependencies

        config = read_yaml(where / preset)
        metadata = robot_metadata(where) if declaration == ROBOT_METADATA else {}
        if isinstance(config, dict) and (needs_model(config) or "resolutions" in metadata):
            try:
                mjcf_dependencies((where / model).resolve(), root=where.resolve(),
                                  materialize=lambda relative: stage(relative.as_posix()))
            except BotLabError as exc:
                raise Refused(str(exc)) from exc


def _read_archive(
    stream,
    where: Path | None,
    *,
    profile_only=False,
    index: ArchiveIndex | None = None,
    assets: dict[str, tuple[Path, int]] | None = None,
) -> list[str]:
    """Inspect before publishing a release. Unpack only for one private run."""
    try:
        with tarfile.open(fileobj=stream, mode="r:") as archive:
            seen: dict[str, tarfile.TarInfo] = {}
            directories: set[str] = set()
            # On Python 3.8–3.10, calling archive.next() directly on an empty tar seeks to -1.
            for member in archive:
                if not member.isfile():
                    raise Refused(f"{member.name!r} is not a regular file")
                path = _relative(member.name)
                if path in seen:
                    raise Refused(f"two files at {path}")
                parents = [path[:i] for i, char in enumerate(path) if char == "/"]
                if path in directories or any(parent in seen for parent in parents):
                    raise Refused(f"file and directory conflict at {path}")
                directories.update(parents)
                seen[path] = member
                if len(seen) > MAX_FILES:
                    raise Refused(f"more than {MAX_FILES} files")
                if member.size < 0 or member.issparse():
                    raise Refused("invalid archive entry")
                if where is not None and not profile_only:
                    _extract_member(archive, member, where)
            if assets:
                for asset_path, (blob_path, asset_size) in assets.items():
                    rel = _relative(asset_path)
                    if rel in seen:
                        raise Refused(f"two files at {rel}")
                    parents = [rel[:i] for i, char in enumerate(rel) if char == "/"]
                    if rel in directories or any(parent in seen or parent in assets for parent in parents):
                        raise Refused(f"file and directory conflict at {rel}")
                    directories.update(parents)
                    if len(seen) + len(assets) > MAX_FILES:
                        raise Refused(f"more than {MAX_FILES} files")
                    if where is not None and not profile_only:
                        materialize_blob(blob_path, where / rel, asset_size)
            if where is not None and profile_only:
                _extract_profile(where, seen, lambda name: _extract_member(archive, seen[name], where), assets)
            if index is not None:
                index.files = {name: (item.offset_data, item.size) for name, item in seen.items()}
                index.assets = dict(assets) if assets else {}
    except tarfile.TarError as error:
        raise Refused(f"not an archive: {error}") from error
    except OSError as error:
        raise Refused(f"cannot write the project: {error}") from error
    return list(seen)


# -- what is deployed, and what ran ---------------------------------------------


def _controller(manifest: dict) -> dict:
    if not isinstance(manifest, dict) or manifest.get("execution_kind") != "controller":
        raise Refused("expected a controller deployment, not a model-service release")
    return manifest


def _archive_and_assets(store: ControllerStore, manifest: dict) -> tuple[dict, Path, dict[str, tuple[Path, int]]]:
    resources = manifest["resources"]
    entry = resources[0]
    path = store.object_path(entry["sha256"])
    if not path.is_file() or path.stat().st_size != entry["size"]:
        raise Refused("controller archive is missing or was not fully uploaded")
    assets: dict[str, tuple[Path, int]] = {}
    for asset in resources[1:]:
        asset_path = _relative(asset["config"]["path"])
        blob_path = store.object_path(asset["sha256"])
        if not blob_path.is_file() or blob_path.stat().st_size != asset["size"]:
            raise Refused(f"controller asset {asset_path!r} is missing or was not fully uploaded")
        assets[asset_path] = (blob_path, asset["size"])
    return entry, path, assets


def _archive_path(store: ControllerStore, manifest: dict) -> Path:
    _, path, _ = _archive_and_assets(store, manifest)
    return path


def _check_archive(store: ControllerStore, manifest: dict, where: Path | None = None,
                   *, target: str = "hil", profile_only=False) -> ArchiveIndex | None:
    entry, path, assets = _archive_and_assets(store, manifest)
    index = None if profile_only else ArchiveIndex()
    with path.open("rb") as stream:
        files = _read_archive(stream, where, profile_only=profile_only, index=index, assets=assets)
    if len(files) != entry["config"]["files"]:
        raise Refused("controller file count differs from the deployment manifest")
    if not {"main.py", "controller.py"}.issubset(files):
        raise Refused("controller deployment requires main.py and controller.py")
    if not profile_only and "control-plan.json" in files:
        _check_plan(path, manifest, target, extra_paths=set(assets))
    if index is not None:
        index.targets.add(target)
    return index


def _check_plan(path: Path, deployment: dict, target: str, *, extra_paths: set[str] | None = None) -> None:
    """Read only text from a previously checked tar. No project imports during admission."""
    from botlab.control_plan import (
        PLAN_FILE,
        BotLabError,
        ignored_project_path,
        is_runtime_result_file,
        validate_control_plan,
    )

    paths = set(extra_paths) if extra_paths else set()
    texts = {}
    total = 0
    try:
        with tarfile.open(path, mode="r:") as archive:
            for item in archive:
                paths.add(item.name)
                if item.name.startswith("assets/") or (
                    item.name != PLAN_FILE and ignored_project_path(Path(item.name))
                ):
                    continue
                total += item.size
                if total > 32 * 1024 * 1024:
                    raise Refused("Control Plan and project text exceed 32 MiB")
                with archive.extractfile(item) as stream:
                    if item.name == PLAN_FILE:
                        raw = stream.read()
                    else:
                        text = stream.read().decode("utf-8")
                        if not is_runtime_result_file(item.name, text):
                            texts[item.name] = text
        document = validate_control_plan(raw, texts, expected_digest=deployment["project_digest"])
        resources = document["manifest"]["resources"]
        robots = {r["id"] for r in resources if r["kind"] == "robot"}
        for item in resources:
            source = item["source"]
            if item["kind"] == "sensor":
                if source not in robots:
                    raise Refused(f"Control Plan sensor references unknown robot {source!r}")
            elif not source.startswith("procedural://") and source not in paths:
                if not any(path.startswith(source + "/") for path in paths):
                    raise Refused(f"Control Plan resource missing from archive: {source!r}")
        runtime = document["manifest"]["runtime"]
        if (runtime["controlHz"] != deployment["control_hz"]
                or runtime["physicsHz"] != deployment["physics_hz"]):
            raise Refused("Control Plan clock differs from the deployment")
        plan_contract.require_target(document, target)
    except (BotLabError, ValueError, KeyError, TypeError) as error:
        raise Refused(f"Invalid Control Plan: {error}") from error


def _build(request: dict) -> tuple[str, str]:
    """Never treat a payload digest, list order or stale selection as a build."""
    if "sha256" in request:
        raise Refused("use the HIL build_id instead of an archive sha256")
    return (_text(request, "project_id", _ID, "the project's id"),
            _text(request, "build_id", _SHA256, "a deployment build ID"))


class _Run:
    """A run going: its record as the page reads it, its process, what it
    printed. ``done`` is set once the record says how it ended."""

    def __init__(self, record: dict, process: subprocess.Popen, log, workspace, idle_marker=None) -> None:
        self.idle_marker = idle_marker
        self.timing: hil_timing.HilTiming | None = None
        self.next_timing_at = 0.0
        self.connection = None
        self.workspace = workspace
        self.record = record
        self.process = process
        self.keyboard = None
        self.motion_tick = 0.0
        self.motion_choices = ()
        self.worker = None
        self.log = log
        self.handoff: authority.Authority | None = None
        self.device_lock = None
        self.exited = threading.Event()
        self.done = threading.Event()
        self.lines: deque[str] = deque(maxlen=KEPT_LINES)
        self.printed = 0  # lines in all, kept or not
        #: Who set out to end it — the page, the service, the watchdog — and
        #: whether it took more than an interrupt.
        self.ended_by: str | None = None
        self.forced = False
        self._lock = threading.Lock()

    def feed(self, line: str, *, live=False) -> None:
        with self._lock:
            if live and self.exited.is_set():
                return
            self.printed += 1
            self.lines.append(line)
            with suppress(OSError):
                self.log.write(line + "\n")
                self.log.flush()

    def tail(self) -> list[list]:
        """The lines kept, each with its number: the first of them is not the first of the run."""
        with self._lock:
            lines = list(self.lines)
        first = self.printed - len(lines)
        return [[first + index, line] for index, line in enumerate(lines)]


def _version() -> str:
    return __version__


def _runtime_record() -> dict:
    """Identify the running environment, even when two builds share a version."""
    from botlab import __version__ as sdk
    from botlab.inference import controller_inference_info

    from .acceleration.hardware import detect_board_name
    from .acceleration.runtime import describe_backends, describe_model_backends, selected

    try:
        inference = controller_inference_info()
    except ValueError as exc:
        raise OmoError(str(exc)) from exc
    inference.setdefault("intra_op_threads", DEFAULT_ORT_THREADS)
    versions = {}
    for name in ("numpy", "mujoco", "onnxruntime", "onnxruntime-gpu"):
        try:
            versions[name] = metadata.version(name)
        except metadata.PackageNotFoundError:
            continue
    result = {"sdk": sdk, "sdk_revision": plan_contract.SDK_REVISION,
              "python": platform.python_version(), "dependencies": versions, "inference": inference,
              "kernel": "python"}
    hardware = detect_board_name()
    if hardware:
        result["hardware"] = hardware
    backends = describe_backends()
    if backends:
        result["backends"] = backends
    selections = selected()
    if selections:
        model_backends = describe_model_backends(selections)
        if model_backends:
            result["model_backends"] = model_backends
    # Read the activated venv once. A later upgrade may change the current link.
    path = Path(sys.prefix).resolve() / "release.json"
    if path.is_file():
        record = json.loads(path.read_text(encoding="utf-8"))
        for field in ("sha256", "wheelhouse_sha256"):
            value = record.get(field)
            if isinstance(value, str) and _SHA256.fullmatch(value):
                result[field] = value
    return result


def host_duration(seconds: float | None) -> list[str]:
    """Only an explicitly timed simulation has a wall-clock deadline."""
    return ["--until-stopped"] if seconds is None else ["--seconds", repr(seconds)]


def host_command(folder: Path, seconds: float | None, timeout: float, namespace: str = "/omo") -> list[str]:
    """``omo ros host`` on a deployed project, from this service's own
    interpreter and environment — so it speaks to the relay that started it,
    on the same graph, and nowhere else. Started through the guard, that it
    takes an interrupt whatever this service does with one."""
    host = [sys.executable, "-u", "-m", "omo", "ros", "host", str(folder)]
    host += [*host_duration(seconds), "--timeout", repr(timeout), "--namespace", namespace]
    return [sys.executable, "-u", "-c", _ORPHAN_GUARD, *host]


def _gunzip_bytes(member: bytes) -> bytes:
    """Decompress one whole gzip member within MAX_CHUNK_BYTES."""
    if len(member) > MAX_CHUNK_BYTES + GZIP_OVERHEAD:
        raise Refused("Blob chunk exceeds the chunk limit")
    # The gzip format, alone: the decoder reads one member and checks its trailer.
    inflater = zlib.decompressobj(zlib.MAX_WBITS | 16)
    try:
        chunk = inflater.decompress(member, MAX_CHUNK_BYTES + 1)
    except zlib.error as error:
        raise Refused(f"Blob chunk gzip member is corrupt: {error}") from error
    if len(chunk) > MAX_CHUNK_BYTES:
        raise Refused("Blob chunk decompresses beyond the chunk limit")
    if not inflater.eof or inflater.unused_data:
        raise Refused("Blob chunk must be exactly one whole gzip member")
    if not chunk:
        raise Refused("Blob chunk must be nonempty")
    return chunk


def _gunzip(request: dict) -> bytes:
    """The chunk a ``blob.put`` carries as one gzip member (``encoding`` is
    ``"gzip"``; ``data`` the member in base64), under the rules the SDK's
    ``dispatch_upload`` keeps for a chunk that travelled raw — base64 within
    the chunk limit, decoded to bytes that are nonempty and no longer than
    the chunk limit — so that the store is given the same thing it would be.

    The member must be whole and alone — a second member, padding or any other
    byte after its trailer is refused. It is decoded to no more than a chunk,
    so a member that would expand past it costs the limit and not its content."""
    if request["encoding"] != "gzip":
        raise Refused('blob.put encoding must be "gzip"')
    encoded = request.get("data")
    if not isinstance(encoded, str) or len(encoded) > ((MAX_CHUNK_BYTES + GZIP_OVERHEAD + 2) // 3) * 4:
        raise Refused("Blob chunk must be base64 within the chunk limit")
    try:
        member = base64.b64decode(encoded, validate=True)
    except ValueError as error:
        raise Refused("Invalid blob chunk base64") from error
    return _gunzip_bytes(member)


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


def _host_environment(*, ort_threads: int | None = None) -> dict[str, str]:
    """Pass only runtime variables, never gateway credentials or SSH sockets."""
    from .ros.runtime import restore_device_environment

    names = {"HOME", "USER", "LANG", "PATH", "TMPDIR", "PYTHONPATH", "LD_LIBRARY_PATH",
             "DYLD_LIBRARY_PATH", "VIRTUAL_ENV", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH",
             "CMAKE_PREFIX_PATH", "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE",
             "CUDA_VISIBLE_DEVICES", "NVIDIA_VISIBLE_DEVICES", "CUDA_DEVICE_ORDER",
             "OMO_POLICY_WARMUP", "OMO_ORT_PROVIDER", "OMO_ORT_THREADS", "OMO_ORT_CPU_OPT", "OMO_ACCELERATORS", "OMO_ROS_VERSION"}
    prefixes = ("ROS_", "RMW_", "MUJOCO_", "OMP_", "OPENBLAS_", "LC_")
    env = {k: v for k, v in os.environ.items() if k in names or k.startswith(prefixes)}
    restore_device_environment(env)
    if ort_threads is not None:
        # A board override wins. Only the controller child sees the project setting.
        env.setdefault("OMO_ORT_THREADS", str(ort_threads))
    env["PYTHONUNBUFFERED"] = "1"
    return env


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


class ControlBusy(Refused):
    """A different authenticated connection is using the controller."""

    def __init__(self):
        super().__init__("Another client controls this device")


class DeviceControl:
    """Serialize launches and mutations across the device's independent page links.

    A connection number is local to a wire. Include the keeper as well, so neither
    a matching stream ID on the other wire nor a reconnect can inherit a lease.
    Never hold the mutex over file work, subprocess I/O or a keeper lock.
    """

    _LOCAL = frozenset({
        "status", "inspect", "projects.list", "ros.topics", "robot.observe",
        "robot.model", "robot.model.read", "robot.alive", "robot.close", "terminal.close",
    })

    def __init__(self, upgrade=None):
        self.upgrade = upgrade
        self._lock = threading.Lock()
        self._owner = None
        self._writer = None
        self._writes = 0

    def capabilities(self, keeper, connection):
        with self._lock:
            busy = self._owner is not None and self._owner != (keeper, connection)
        return {"multi_client": 1, **({"control_busy": True} if busy else {})}

    def release(self, keeper, connection):
        with self._lock:
            if self._owner == (keeper, connection):
                self._owner = None

    @contextmanager
    def request(self, keeper, connection, op):
        if op in self._LOCAL:
            yield
            return
        peer = keeper, connection
        with self._lock:
            if self._owner not in (None, peer) or self._writer not in (None, peer):
                raise ControlBusy()
            # Reserve before project preparation. Concurrent terminal requests
            # and a nested cancellation may belong to the same page.
            claim = op == "start" and self._owner is None
            if claim:
                self._owner = peer
            self._writer = peer
            self._writes += 1
        try:
            yield
        finally:
            if claim and not keeper.running:
                self.release(*peer)  # failed, cancelled or awaiting approval
            with self._lock:
                self._writes -= 1
                if not self._writes:
                    self._writer = None


class Keeper:
    """Answers management on ``bus`` — the adapter's side of the stream — for
    the device this runs on. The management thread serializes requests but
    services heartbeats while a worker prepares a project. The control host it starts
    is a process of this device, kept in the root and ended by the page's
    word, by its own time running out, or by the service's end."""

    def __init__(
        self,
        bus,
        root: Path,
        *,
        command: Callable[[Path, float | None, float], list[str]] | None = None,
        simulation=None,
        channel=None,
        preload=False,
        cpu_clusters=None,
        device: str | None = None,
        inspection: Callable[[], dict] | None = None,
        upgrade=None,
        control: DeviceControl | None = None,
        ros: str | None = None,
        ros_version: int | None = None,
        ros_topics: Callable[[], dict] | None = None,
        namespace: str = "/omo",
        timeout: float = 5.0,
        grace: float = GRACE_S,
        terminal_command=None,
        shell_cmd=None,
    ) -> None:
        self._bus = bus
        self._store = ControllerStore(root.resolve())
        self._archives: OrderedDict[tuple[str, str], ArchiveIndex] = OrderedDict()
        self._runs = self._store.root / "runs"
        self._command = command or (
            lambda folder, seconds, wait: host_command(folder, seconds, wait, namespace)
        )
        self._simulation = simulation
        self._channel = channel
        self._preload = preload and channel is not None and standby.SUPPORTED
        self._warm = standby.Standby()
        self._cpu_clusters = cpu_clusters
        self._device = device if channel is not None else None
        self._monitor = None
        self._model = None
        self._runtime = _runtime_record()
        self._inspection = inspection
        self._upgrade = upgrade
        self._control = control
        self._ros = ros
        self._ros_version = ros_version
        self._ros_topics_provider = ros_topics
        self._namespace = namespace
        self._timeout = timeout
        self._grace = grace
        self._queue: queue.Queue = queue.Queue()
        self._terminal_queue: queue.Queue = queue.Queue()
        self._deferred = deque()  # only the management thread touches this
        self._thread: threading.Thread | None = None
        self._terminal_thread: threading.Thread | None = None
        self._preparation: threading.Thread | None = None
        self._compilation_finished = threading.Event()
        self._closing = threading.Event()
        self._lock = threading.Lock()
        self._run: _Run | None = None
        self._last: dict | None = None
        self._connection = None
        self._terminal_connection = None
        self._approval: PendingApproval | None = None
        self._owner = object()
        self._terminals = terminal.TerminalManager(
            self._terminal_event,
            shell_cmd=shell_cmd if shell_cmd is not None else terminal_command,
        )
        self._ops = {
            "status": self._status,
            "inspect": self._inspect,
            "robot.probe": self._probe,
            **dict.fromkeys(UPLOAD_OPS, self._upload),
            "projects.list": lambda _: {"projects": self._store.list()},
            "projects.load": self._load,
            "projects.remove": self._remove,
            "start": self._start,
            "robot.observe": self._observe,
            "robot.model": self._robot_model,
            "robot.model.read": self._robot_model,
            "robot.close": self._detach,
            "robot.alive": self._alive,
            "robot.input": self._input,
            "robot.motion": self._motion,
            "hil.preview": self._preview,
            "ros.topics": self._ros_topics,
            "ownership.approve": self._approve,
            "reset": self._reset,
            "stop": self._stop,
            "log": self._log,
            "system.stage": self._system,
            "system.put": self._system,
            "system.install": self._system,
            "system.install_plugin": self._system,
            "terminal.open": self._terminal_open,
            "terminal.input": self._terminal_input,
            "terminal.resize": self._terminal_resize,
            "terminal.close": self._terminal_close,
        }

    def start(self, *, secondary=False) -> None:
        self._runs.mkdir(parents=True, exist_ok=True)
        if not secondary:
            self._sweep()
            self._recall()
        self._bus.subscribe(REQUEST, self._asked)
        self._thread = threading.Thread(target=self._work, name="omo-manage", daemon=True)
        self._thread.start()
        self._terminal_thread = threading.Thread(target=self._work_terminal, name="omo-terminal-ops", daemon=True)
        self._terminal_thread.start()

    def prepare(self) -> None:
        """Do the one-time work of the installation and of every deployed project now, in the
        background, so that starting a controller has none of it left."""
        def convert():
            for project in self._store.list():
                self._accelerate(project["id"], project["current_build_id"])

        def work():
            try:
                print(control_loop.compile_once(self._closing), flush=True)
            finally:
                self._compilation_finished.set()
            if converts() and not self._closing.is_set():
                threading.Thread(target=convert, daemon=True).start()

        self._preparation = threading.Thread(target=work, name="omo-prepare", daemon=True)
        self._preparation.start()

    def close(self) -> None:
        """Answer what was asked, end a run that is going, and stop."""
        self._closing.set()
        try:
            self._archives = OrderedDict()  # An in-flight preparation can finish on the old index.
            if self._preparation is not None:
                self._preparation.join()
            thread = self._thread
            terminal_thread = self._terminal_thread
            if thread is None and terminal_thread is None:
                return
            self._thread = None
            self._terminal_thread = None
            self._queue.put(None)
            self._terminal_queue.put(None)
            # Finish any in-flight start step before service exit.
            if thread is not None:
                thread.join()
            if terminal_thread is not None:
                terminal_thread.join()
            with self._lock:
                run = self._run
            if run is not None:
                self._end(run, "service")
        finally:
            self._warm.close()
            self._terminals.close_all()

    @property
    def running(self) -> bool:
        with self._lock:
            return self._run is not None

    # -- what comes over the bus ----------------------------------------------

    def _asked(self, message: str | tuple[dict, bytes]) -> None:
        """A frame on the request topic: a request if it names itself, and
        then queued; what does not is dropped — there is nobody to answer to."""
        if isinstance(message, tuple) and len(message) == 2:
            meta, raw = message
            if not isinstance(meta, dict) or not isinstance(raw, (bytes, bytearray)) or "_binary" in meta:
                return
            request = {**meta, "_binary": bytes(raw)}
        elif isinstance(message, str):
            try:
                request = json.loads(message)
            except ValueError:
                return
            if isinstance(request, dict) and "_binary" in request:
                return
        else:
            return
        if (
            not isinstance(request, dict)
            or isinstance(request.get("id"), bool)
            or not isinstance(request.get("id"), int)
            or not isinstance(request.get("op"), str)
        ):
            return
        if request["op"] in ("terminal.open", "terminal.input", "terminal.resize", "terminal.close"):
            # Interactive terminal ops run on their own lane so play/deploy/start preparation never blocks them.
            self._terminal_queue.put((self._bus.connection, request))
            return
        self._queue.put((self._bus.connection, request, time.monotonic()))

    def _work_terminal(self) -> None:
        try:
            while True:
                try:
                    if self._closing.is_set():
                        break
                    asked = self._terminal_queue.get(timeout=0.5)
                except queue.Empty:
                    if (self._terminal_connection is not None
                            and not self._bus.is_current(self._terminal_connection)):
                        self._terminals.close_all()
                        self._terminal_connection = None
                    continue
                if asked is None or self._terminal_thread is None:
                    break
                connection, request = asked
                if not self._bus.is_current(connection):
                    continue
                if self._terminal_connection != connection:
                    self._terminals.close_all()
                    self._terminal_connection = connection
                try:
                    answer = self._dispatch(connection, request)
                except (OmoError, HilError) as error:
                    answer = {"ok": False, "error": str(error)}
                except Exception as error:
                    answer = {"ok": False, "error": f"the service failed: {type(error).__name__}: {error}"}
                self._bus.publish(REPLY, json.dumps({"id": request["id"], **answer}),
                                  expected_connection=connection)
        finally:
            self._terminals.close_all()

    def _report_initialization(self) -> None:
        """A listening gateway alone cannot confirm the management loop is usable."""
        error = None
        try:
            control_loop.require()
            self._status({})
        except Exception as exc:
            error = str(exc) or type(exc).__name__
        try:
            self._upgrade.report_initialization(error)
        except OSError as exc:
            # The installer has its own deadline. Keep serving status and logs.
            print(f"omo: cannot report initialization: {exc}", file=sys.stderr, flush=True)

    def _work(self) -> None:
        try:
            while True:
                if self._upgrade is not None and self._compilation_finished.is_set() and not self._closing.is_set():
                    self._compilation_finished.clear()
                    self._report_initialization()
                run = self._run
                if (run is not None and run.timing is not None and not run.exited.is_set()
                        and time.monotonic() >= run.next_timing_at):
                    run.next_timing_at = time.monotonic() + HIL_LOG_INTERVAL
                    # No formatting, statistics or file writes on the simulation thread.
                    with suppress(Exception):
                        snapshot = self._simulation.timing_snapshot()
                        if snapshot:
                            details, rows = snapshot
                            stats = {**details, **hil_timing.summary(rows)}
                            run.feed("omo-hil: " + json.dumps(stats, allow_nan=False), live=True)
                try:
                    if self._closing.is_set():
                        break
                    asked = self._deferred.popleft() if self._deferred else self._queue.get(timeout=0.5)
                except queue.Empty:
                    if self._connection is not None and not self._bus.is_current(self._connection):
                        self._drop_link()
                        self._cancel_uploads()
                        self._connection = None
                    continue
                if asked is None or self._thread is None:
                    break
                connection, request, arrived = asked
                if not self._bus.is_current(connection):
                    continue
                if self._expired(connection, request, arrived):
                    continue
                if self._connection != connection:
                    self._drop_link()
                    self._cancel_uploads()
                    self._approval = None
                    self._connection, self._owner = connection, object()
                self._answer(request)
        finally:
            self._close_monitor()
            self._cancel_uploads()
            self._terminals.close_all()

    def _expired(self, connection, request: dict, arrived: float) -> bool:
        # Backlogged messages cannot renew a lease or initiate a delayed handoff.
        if (request["op"] == "robot.alive" or request.get("mode") == "real") and time.monotonic() - arrived >= 1:
            self._bus.publish(REPLY, json.dumps({"id": request["id"], "ok": False,
                               "error": "Expired real session request"}), expected_connection=connection)
            return True
        return False

    def _prepare(self, work, *, stream=None, cancellable=True, interrupt=None, model_download=False):
        """Run file work off the management thread without handing over the session.

        Only service the original connection's heartbeats and cancellation here.
        Even status can take the store lock held by the worker. Replay other
        requests in order, with their original arrival times, after preparation.
        The completion marker goes through the same FIFO so a close already in
        the queue wins. Join before the caller can clean up the workspace.
        """
        cancelled = False

        def one_time():
            # The service stays on the small cores; this one-time file work may use every core it may.
            with placement(loading_cpus(self._cpu_clusters)):
                return work()

        with ThreadPoolExecutor(max_workers=1, thread_name_prefix="omo-project") as worker:
            result = worker.submit(one_time)
            result.add_done_callback(self._queue.put)
            while True:
                asked = self._queue.get()
                if asked is result:
                    break
                if asked is None or self._closing.is_set():
                    raise Refused("Service closing during project preparation")
                connection, request, arrived = asked
                if not self._bus.is_current(connection) or self._expired(*asked):
                    continue
                op = request["op"]
                if model_download and cancelled and op == "robot.observe":
                    # A close already acknowledged may be followed immediately
                    # by selection of another project. Never defer a start.
                    self._deferred.append(asked)
                    continue
                if op in ("start", "robot.observe", "robot.probe"):
                    # Never replay a queued start after a stop, even on reconnect.
                    self._bus.publish(REPLY, json.dumps({"id": request["id"], "ok": False,
                                       "error": "Project preparation in progress"}), expected_connection=connection)
                    continue
                urgent = op == "robot.alive" or (cancellable and op in ("robot.close", "stop"))
                if connection != self._connection or not urgent:
                    self._deferred.append(asked)
                    continue
                if ((op == "robot.close" and stream and request.get("stream") == stream)
                        or (op == "stop" and request.get("user_stop") is not True)):
                    cancelled = True
                    if interrupt is not None:
                        interrupt.set()
                self._answer(request)
        if cancelled or self._closing.is_set() or not self._bus.is_current(self._connection):
            raise Refused("Request cancelled during project preparation")
        return result.result()

    def _cancel_uploads(self) -> None:
        self._store.cancel_stagings(self._owner)
        if self._upgrade is not None:
            self._upgrade.cancel()

    def _dispatch(self, connection, request):
        op = self._ops.get(request["op"])
        if op is None:
            raise Refused(f"no such request: {request['op']}")
        if self._control is None:
            return {"ok": True, **op(request)}
        try:
            with self._control.request(self, connection, request["op"]):
                return {"ok": True, **op(request)}
        except ControlBusy as error:
            return {"ok": False, "code": "control_busy", "error": str(error)}

    def _answer(self, request: dict) -> None:
        if request["op"] not in {"ownership.approve", "status", "log", "projects.list", "inspect",
                                 "robot.alive", "robot.input", "robot.probe", "robot.model", "robot.model.read"}:
            self._approval = None
        try:
            answer = self._dispatch(self._connection, request)
        except ApprovalRequired as error:
            if self._bus.paired_browser(self._connection):
                self._approval = PendingApproval.issue(error, request["build_id"])
                answer = {
                    "ok": False, "code": "ownership_required",
                    "error": "Review the project startup and shutdown steps in BotLab before running.",
                    "review": {**asdict(self._approval), "lifecycle": asdict(error.lifecycle)},
                }
            else:
                answer = {"ok": False, "error": str(error)}
        except (OmoError, HilError) as error:
            answer = {"ok": False, "error": str(error)}
        except Exception as error:  # the service's own fault, said as whose it is
            answer = {"ok": False, "error": f"the service failed: {type(error).__name__}: {error}"}
        self._bus.publish(REPLY, json.dumps({"id": request["id"], **answer}),
                          expected_connection=self._connection)

    def _run_event(self, run, event):
        # A standalone simulation can outlive a link. Paired pages on a
        # multi-client board must never receive a predecessor's live events.
        connection = run.connection if self._control else None
        self._stream_event(connection, event, run=run.record)

    def _terminal_event(self, event: dict) -> None:
        """Terminal output and exit go to the page that owns the session."""
        connection = self._terminal_connection if self._terminal_connection is not None else self._connection
        self._bus.publish(EVENT, json.dumps(event), expected_connection=connection)

    # -- the requests ----------------------------------------------------------

    def _terminal_open(self, request: dict) -> dict:
        try:
            return self._terminals.open(
                cols=request.get("cols", terminal.DEFAULT_COLS),
                rows=request.get("rows", terminal.DEFAULT_ROWS),
            )
        except (ValueError, OSError) as error:
            raise Refused(str(error)) from error

    def _terminal_input(self, request: dict) -> dict:
        try:
            self._terminals.write(request.get("session"), request.get("data"))
        except (ValueError, OSError) as error:
            raise Refused(str(error)) from error
        return {}

    def _terminal_resize(self, request: dict) -> dict:
        try:
            return self._terminals.resize(
                request.get("session"), request.get("cols"), request.get("rows"),
            )
        except (ValueError, OSError) as error:
            raise Refused(str(error)) from error

    def _terminal_close(self, request: dict) -> dict:
        try:
            self._terminals.close(request.get("session"))
        except (ValueError, OSError) as error:
            raise Refused(str(error)) from error
        return {}

    def _inspect(self, request: dict) -> dict:
        # Inspection is read-only and cannot select a profile or trigger a handoff.
        if self._inspection is None:
            raise Refused("no read-only profile configured")
        return {"inspection": self._inspection()}

    def _ros_topics(self, request: dict) -> dict:
        if self._ros_topics_provider is not None:
            result = self._ros_topics_provider()
        else:
            from .ros.topics import list_topics
            result = list_topics()
        if (not isinstance(result, dict) or result.get("ros_version") not in (1, 2)
                or not isinstance(result.get("topics"), list)):
            raise Refused("ROS topic query returned an invalid result")
        ros = result.get("ros")
        return {"ros_version": result["ros_version"],
                "ros": self._ros if ros is None else ros,
                "topics": result["topics"]}

    def _probe(self, request: dict) -> dict:
        from .real.probe import run_probe

        self._paired()
        self._not_upgrading()
        if self.running or self._monitor is not None:
            raise Refused("Read-only discovery requires an idle device, without active capture")
        if request.keys() != {"id", "op", "query"}:
            raise Refused("Expected only a read-only probe query")
        return {"probe": self._prepare(lambda: run_probe(
            request["query"], env=_host_environment(), device=self._device, version=self._ros_version,
        ))}

    def _control_status(self):
        return self._control.capabilities(self, self._connection) if self._control else {}

    def _status(self, request: dict) -> dict:
        with self._lock:
            control = self._control_status()
            run = self._run.record if self._run is not None else self._last
            if control.get("control_busy"):
                run = None
        paired = bool(self._device and self._bus.paired_browser(self._connection))
        return {
            "service": "omo",
            "capabilities": {
                **control,
                "control_plan": plan_contract.capabilities(),
                "simulation": self._simulation is not None,
                "pause": self._simulation is not None,
                "inspect": self._inspection is not None,
                "hardware_output": False,
                "hal_or_hardware_watchdog": "unknown",
                **({"robot_debug": 1, "robot_sample": robot_sample.ENCODING, "robot_probe": 1} if paired else {}),
                **({"upgrade": self._upgrade.capability()} if paired and self._upgrade else {}),
                **({"direct_link": DIRECT_LINK} if self._simulation is not None and self._channel is not None else {}),
                **({"terminal": 1} if terminal.is_supported() else {}),
                "ros_topics": True,
                "projects": 1, "deploymentVersions": 1, "stagedDeploy": 1,
                "gzipUpload": 1, "binaryUpload": 1, "splitBlobs": 1,
            },
            "simulation": self._simulation.status() if self._simulation is not None else None,
            "version": _version(),
            "runtime": self._runtime,
            "python": platform.python_version(),
            "ros": self._ros,
            "ros_version": self._ros_version,
            "namespace": self._namespace,
            "root": str(self._store.root),
            "chunk": CHUNK,
            "projects": self._store.list(),
            "run": run,
            "upgrade": self._upgrade.status() if self._upgrade is not None else None,
        }

    def _system(self, request: dict) -> dict:
        self._paired()
        if self._upgrade is None:
            raise Refused("this OMO was not installed by the board installer and cannot upgrade itself")
        if request["op"] == "system.put":
            return self._upgrade.put(request)
        if request["op"] == "system.stage":
            return self._upgrade.stage(request)
        if self.running or self._monitor is not None:
            raise Refused("Stop the active controller and close robot debugging before upgrading OMO")
        if request["op"] == "system.install_plugin":
            return self._upgrade.install_plugin(request)
        return self._upgrade.install()

    def _not_upgrading(self) -> None:
        # The upgrade restarts this service. Nothing may be controlling a robot then.
        upgrade = self._control.upgrade if self._control else self._upgrade
        if upgrade is not None and upgrade.active:
            raise Refused("An OMO upgrade is in progress")

    def _upload(self, request: dict) -> dict:
        op = request["op"]
        with self._store.transaction():
            if op == "projects.stage":
                _controller(request.get("manifest"))
            elif op == "projects.commit":
                manifest = self._store.staged_manifest(request.get("staging"), self._owner)
                index = _check_archive(self._store, _controller(manifest))
                # Publication verifies even a deduplicated blob's SHA-256.
                # Never admit the ranges of an unsuccessful staging.
                reply = dispatch_upload(self._store, self._owner, request)
                self._remember_archive(manifest, index)
                return reply
            elif op == "blob.put" and "_binary" in request:
                raw = request["_binary"]
                if "encoding" in request:
                    if request["encoding"] != "gzip":
                        raise Refused('blob.put encoding must be "gzip"')
                    content = _gunzip_bytes(raw)
                else:
                    if not 0 < len(raw) <= MAX_CHUNK_BYTES:
                        raise Refused("Blob chunk must be nonempty and within the chunk limit")
                    content = raw
                return self._store.put_blob(request.get("staging"), request.get("sha256"),
                                            content, self._owner)
            elif op == "blob.put" and "encoding" in request:
                # Decoded here, under the rules dispatch_upload keeps for a chunk, and given to the
                # store as it is: back through base64 and dispatch_upload it would be decoded again.
                return self._store.put_blob(request.get("staging"), request.get("sha256"),
                                            _gunzip(request), self._owner)
            return dispatch_upload(self._store, self._owner, request)

    def _load(self, request: dict) -> dict:
        project, build = _build(request)
        with self._store.transaction():
            _controller(self._store.manifest(project, build))
            self._store.select(project, build)
            loaded = {"loaded": {"project_id": project, "build_id": build},
                      "project": self._store.summary(project)}
        if self._preload and not self.running:
            self._warm.select((project, build), self._preload_project)
        elif converts():
            threading.Thread(target=self._accelerate, args=(project, build), daemon=True).start()
        return loaded

    @contextmanager
    def _preload_project(self, key):
        """Prepare computation only. Neither project source nor lifecycle hooks may run here."""
        workspace = _Workspace(prefix="standby-", dir=self._runs)
        with workspace as name:
            folder = Path(name)
            with placement(loading_cpus(self._cpu_clusters)):
                self._unpack(*key, workspace, current=True)
                settings = project_settings(folder / MANIFEST_PATH)
                prepared = self._prepare_models(folder, settings.ort_threads)
                self._runtime = prepared.runtime
                if not (folder / "control-plan.json").is_file() or not control_loop.ready():
                    yield None
                    return
                env = _host_environment(ort_threads=settings.ort_threads)
            yield folder, env, settings, self._cpu_clusters, _ORPHAN_GUARD, prepared

    def _accelerate(self, project: str, build: str) -> None:
        """Prepare a project's models for the board ahead of its first run."""
        workspace = _Workspace(prefix="accelerate-", dir=self._runs)
        with workspace as folder:
            try:
                self._unpack(project, build, workspace)
                threads = project_settings(Path(folder) / MANIFEST_PATH).ort_threads
                self._runtime = self._prepare_models(Path(folder), threads).runtime
            except (OmoError, HilError):
                return  # Removed or replaced meanwhile. A start checks and reports it itself.

    def _prepare_models(self, folder: Path, ort_threads: int, **options):
        backend = project_backend()
        bindings = bundle_bindings(backend)
        # GPU choices are recorded per project but never exported as artifact directories.
        choices = {} if backend == "gpu" else bindings
        lines = prepare_project(folder, ort_threads=ort_threads, bindings=choices, **options)
        return standby.PreparedModels(lines, bindings, self._model_runtime(choices))

    def _model_runtime(self, choices):
        """Report this controller's choices even when another deployment is preparing."""
        from .acceleration.runtime import describe_model_backends

        if choices is None:
            return self._runtime
        runtime = dict(self._runtime)
        runtime.pop("model_backends", None)
        models = describe_model_backends(choices)
        if models:
            runtime["model_backends"] = models
        return runtime

    def _remove(self, request: dict) -> dict:
        project, build = _build(request)
        with self._lock:
            if self._run and self._run.record["build_id"] == build:
                raise Refused("stop the active run before removing its deployment")
        with self._store.transaction():
            _controller(self._store.manifest(project, build))
            removed = self._store.remove(project, build)
            self._archives.pop((project, build), None)
        self._warm.discard((project, build))
        return removed

    def _approve(self, request: dict) -> dict:
        pending, self._approval = self._approval, None

        def check():
            if self._closing.is_set() or self._thread is None or not self._bus.paired_browser(self._connection):
                raise Refused("The paired browser disconnected")

        check()
        if pending is None or self.running:
            raise Refused("No pending controller review. Click Run again in BotLab.")
        # Review verifies the entire archive too. Keep its transaction atomic:
        # a close or stop cannot undo an approval already saved on disk.
        return self._prepare(lambda: pending.confirm(self._store, request, check), cancellable=False)

    def _paired(self):
        if not self._device or self._thread is None or not self._bus.paired_browser(self._connection):
            raise Refused("This requires a paired browser on the board gateway")

    def _stream_event(self, connection, event, **payload):
        self._bus.publish(EVENT, json.dumps({"event": event, **payload}, allow_nan=False),
                          expected_connection=connection)

    def _stream_frame(self, connection, frame):
        self._bus.publish_frame(frame, expected_connection=connection)

    def _close_monitor(self):
        if self._model is not None:
            self._model.source.close()
            self._model = None
        monitor, self._monitor = self._monitor, None
        if monitor:
            monitor.close()

    def _drop_link(self):
        self._terminals.close_all()
        self._close_monitor()
        with self._lock:
            run = self._run
        if run and run.record["mode"] == "real" and run.connection == self._connection:
            # EOF cancels even if the sender is still preparing a handoff.
            # The sender remains responsible for stop, receipt and restoration.
            run.process.stdin.close()

    def _detach(self, request):
        stream = request.get("stream")
        if self._monitor and self._monitor.stream == stream:
            self._close_monitor()
        with self._lock:
            run = self._run
        if run and stream and run.connection == self._connection and run.record.get("stream") == stream:
            self._end(run, "page")
        return {}

    def _alive(self, request):
        from .real.monitor import heartbeat
        self._paired()
        stream = request.get("stream")
        with self._lock:
            run = self._run
        if (run and stream and run.record.get("stream") == stream
                and run.connection == self._connection and not run.ended_by):
            heartbeat(run.process)
        elif self._monitor and self._monitor.stream == stream:
            heartbeat(self._monitor.process)
        return self._control_status()

    @staticmethod
    def _reject_motion_override(request):
        # A confirmation for a selected motion cannot authorize the deployed default.
        if "parameters" in request or "motion_id" in request:
            raise Refused("This device does not support real motion selection or switching")

    def _motion(self, request):
        from .real.keyboard import INPUT_TTL
        self._paired()
        with self._lock:
            run = self._run
            if (not run or run.connection != self._connection or not run.motion_choices or not run.keyboard
                    or run.ended_by or run.exited.is_set() or run.record.get("restoring")
                    or request.get("device_id") != self._device or request.get("project_id") != run.record["project"]
                    or request.get("build_id") != run.record["build_id"] or request.get("run_id") != run.record["id"]
                    or any(type(request.get(k)) is not int or not 0 <= request[k] < 2**53
                           for k in ("run_id", "motion_id", "seq", "frame"))):
                raise Refused("No matching live session with motion switching enabled")
            status = run.record.get("motion_status")
            target, seq, frame = request["motion_id"], request["seq"], request["frame"]
            if (not status or status["state"] not in ("active", "rejected") or seq <= status["seq"]
                    or target not in run.motion_choices or target == status["motion_id"]
                    or not 0 < frame <= status["frame"] or time.monotonic() - run.motion_tick >= INPUT_TTL):
                raise Refused("Motion request unavailable, repeated or stale. Stop and reselect.")
            if not run.keyboard.motion(run.motion_tick, seq, target, frame):
                raise Refused("Motion request channel unavailable")
            run.record = {**run.record, "motion_status": dict(status, state="pending", seq=seq)}
            return {"accepted": True}

    def _input(self, request):
        """A snapshot never renews the lease or changes the selected deployment."""
        self._paired()
        self._reject_motion_override(request)
        with self._lock:
            run = self._run
            if (not run or run.keyboard is None or run.connection != self._connection
                    or run.record["mode"] != "real" or run.record.get("calibration") is not None
                    or run.ended_by or run.exited.is_set() or run.record.get("restoring")
                    or type(request.get("run_id")) is not int or request["run_id"] != run.record["id"]
                    or not request.get("stream") or request["stream"] != run.record.get("stream")):
                raise Refused("No matching live policy for driving input")
            return {"accepted": run.keyboard.receive(request, time.monotonic())}

    def _remember_archive(self, manifest, index):
        """Called under the store lock, after both archive and digest checks."""
        archives = self._archives
        if index is None or self._closing.is_set():
            return
        key = manifest["project"]["id"], manifest["build_id"]
        archives[key] = index
        archives.move_to_end(key)
        if len(archives) > KEPT_ARCHIVES:
            archives.popitem(last=False)

    def _unpack(self, project, build, workspace, *, current=False, target="hil", profile_only=False, prepared=False):
        with self._store.transaction():
            if current and self._store.summary(project)["current_build_id"] != build:
                raise Refused("Select the current deployed build before using real hardware")
            # The build digest covers the project, blob and clocks. Verify it and
            # the actual bytes under the store lock even on a warm start.
            deployed = _controller(self._store.manifest(project, build, verify_files=True))
            folder = Path(workspace.name)
            archives, key = self._archives, (project, build)
            if profile_only or key not in archives:
                index = _check_archive(self._store, deployed, folder, target=target, profile_only=profile_only)
                self._remember_archive(deployed, index)
                return deployed

            index = archives[key]
            path = _archive_path(self._store, deployed)
            if target not in index.targets and "control-plan.json" in index.files:
                _check_plan(path, deployed, target, extra_paths=set(index.assets))
                index.targets.add(target)
            try:
                if prepared:
                    # The worker owns the policy. Profile validation and the live sender still
                    # need the same robot declaration and model dependencies as observation.
                    with path.open("rb", buffering=0) as source:
                        _extract_profile(folder, index.files, partial(index.copy_member, source, folder), index.assets)
                else:
                    index.copy_to(path, folder)
            except OSError as error:
                raise Refused(f"cannot write the project: {error}") from error
            archives.move_to_end(key)
            return deployed

    def _observe(self, request):
        from .real.monitor import Monitor, heartbeat
        self._paired()
        if self.running:
            raise Refused("Stop the active controller first")
        self._not_upgrading()
        selection = _build(request)
        stream = _text(request, "stream", re.compile(r"[A-Za-z0-9_-]{16,64}"), "stream")
        if not self._bus.takes_frames:
            raise Refused("Real debugging requires a page that speaks OMOB")
        self._close_monitor()
        workspace = _Workspace(prefix="observe-", dir=self._runs)
        try:
            self._prepare(lambda: self._unpack(*selection, workspace, current=True, profile_only=True),
                          stream=stream)
            self._paired()
            self._monitor = Monitor(workspace, self._device, selection, stream, self._connection,
                                    self._stream_event, _host_environment(), self._stream_frame)
            heartbeat(self._monitor.process)
            return {"stream": stream, "robot_model": 1,
                    "real_motion": self._monitor.manifest.document.get("real_motion"),
                    "blocked": self._monitor.blocked, "motion": self._monitor.motion,
                    "sender_watchdog": self._monitor.manifest.document["protection"]["sender_watchdog"],
                    "calibration_motion": self._monitor.calibration_motion,
                    "calibration_blocked": self._monitor.calibration_blocked,
                    "calibration_coordinates": self._monitor.calibration_coordinates,
                    "calibration_version": self._monitor.calibration_version,
                    "stop_mode": self._monitor.stop_mode}
        except BaseException:
            workspace.cleanup()
            raise

    def _robot_model(self, request):
        from .real import model

        read = request["op"] == "robot.model.read"
        fields = {"op", "id", "project_id", "build_id", "stream"}
        if read:
            fields.update(("index", "offset"))
        if request.keys() != fields:
            raise Refused("Expected only the robot model request fields")
        selection = _build(request)
        monitor = self._monitor

        def check():
            self._paired()
            if (not monitor or monitor is not self._monitor or monitor.connection != self._connection
                    or monitor.selection != selection or monitor.stream != request["stream"]
                    or self.running or monitor.process.poll() is not None):
                raise Refused("No matching live observation for the robot model")

        check()
        if read:
            if self._model is None:
                raise Refused("Request the robot model inventory first")
            return self._model.read(request["index"], request["offset"], model.CHUNK)
        if self._model is None:
            # The monitor workspace may omit dependencies and is removed by
            # its reader on exit. Use the verified build, never a client path.
            asset = monitor.manifest.document["robot"]["model_asset"]
            with ExitStack() as handles:
                def prepare():
                    with self._store.transaction():
                        deployed = _controller(self._store.manifest(*selection, verify_files=True))
                        _, path, assets = _archive_and_assets(self._store, deployed)
                        source = handles.enter_context(path.open("rb"))
                        return model.index(source, asset, assets=assets)

                indexed = self._prepare(prepare, stream=monitor.stream, model_download=True)
                check()
                self._model = indexed
                handles.pop_all()  # _close_monitor now owns this handle.
        return self._model.manifest(model.CHUNK)

    def _physical(self, request, project, build):
        self._paired()
        from .real.motion import select
        if "parameters" in request:
            self._reject_motion_override(request)
        monitor = self._monitor
        if (not monitor or monitor.connection != self._connection or monitor.selection != (project, build)
                or request.get("stream") != monitor.stream or request.get("device") != self._device
                or "seconds" in request or "timeout" in request):
            raise Refused("Select the observed device and build for a new real session")
        motion = select(monitor.manifest.document, request)
        calibrating = "calibration" in request
        blocked = monitor.calibration_blocked if calibrating else monitor.blocked
        if blocked:
            raise Refused(blocked)
        if calibrating:
            last, positions = monitor.last_joint or (None, None)
        else:
            last = monitor.last
        if last is None:
            raise Refused("Joint measurements required" if calibrating else "Calibrated measurements required")
        if request.get("confirm_motion") is not True or "checks" in request:
            raise Refused("Motion was not confirmed for this session")
        options = {"confirm_motion": request["confirm_motion"], "stream": monitor.stream,
                   "stop_mode": monitor.stop_mode}
        if motion is not None:
            options["start_motion"] = motion
            spec = monitor.manifest.document["real_motion"]
            if "transition" in spec:
                options["switch_choices"] = [row["value"] for row in spec["options"]]
        if calibrating:
            from .real.ros_port import require_output
            from .real.sine import Sine
            # Refuse an impossible pose while observation is still running, before
            # on_start. The sender rechecks the actual origin after takeover.
            sine = Sine(require_output(monitor.manifest, self._device, calibration=True), request["calibration"])
            sine.check_origin(positions)
            options["calibration"] = request["calibration"]
        return options

    def _start(self, request: dict) -> dict:
        start_at = time.monotonic()
        project, build = _build(request)
        seconds = _number(request, "seconds", 1e-3, MAX_SECONDS) if "seconds" in request else None
        timeout = _number(request, "timeout", 0.1, 60.0) if "timeout" in request else self._timeout
        physical = None
        if request.get("mode") == "real" and self._device:
            physical = self._physical(request, project, build)
            physical["start_at"] = start_at
        elif (request.get("mode", "simulation") != "simulation"
              or any(k in request for k in ("checks", "confirm_motion", "calibration", "stream"))):
            raise Refused("the web service only starts simulations")
        with self._lock:
            if self._run is not None:
                raise Refused(f"a run is going (run {self._run.record['id']})")
        self._not_upgrading()
        if self._simulation is not None and not physical:
            self._simulation.check_ready()
        number = self._next_run_number()
        workspace = _Workspace(prefix="controller-", dir=self._runs)
        lock = seat = timing = None
        try:
            calibrating = physical is not None and "calibration" in physical
            # Capture the verified profile on the management thread. A close
            # request may detach the monitor while the worker checks the archive.
            observed = self._monitor.manifest if calibrating else None

            interrupt = threading.Event()

            def cancelled():
                return (interrupt.is_set() or self._closing.is_set()
                        or not self._bus.is_current(self._connection))

            def unpack():
                # Only the private workspace is writable, never the deployed release.
                worker = None
                if self._preload and not calibrating:
                    worker = self._warm.take((project, build), _host_environment,
                                             deadline=start_at + TIMEOUT, cancelled=cancelled,
                                             physical=bool(physical))
                    if cancelled():
                        raise Refused("Request cancelled during project preparation")
                deployed = self._unpack(project, build, workspace, current=bool(physical),
                                        target="real" if physical else "hil", profile_only=calibrating,
                                        prepared=worker is not None)
                # Same build and archive digest. Reuse the settings already
                # validated at observation, including the bound damping plan.
                settings = observed.settings if calibrating else project_settings(Path(workspace.name) / MANIFEST_PATH)
                return deployed, settings, worker

            stream = physical["stream"] if physical else None
            deployed, settings, worker = self._prepare(unpack, stream=stream, interrupt=interrupt)
            lifecycle = settings.lifecycle
            if lifecycle is not None:
                # Persisted approval never elevates an unpaired client.
                if self._device:
                    self._paired()
                require_approved(self._store.root, project, lifecycle)

            def finish_preparation():
                # The page waits 120 s for a start, so both share one limit.
                if not physical:
                    control_loop.wait(TIMEOUT + start_at - time.monotonic())
                control_loop.require()
                # The built-in sine generator never opens a project policy or model.
                if worker:
                    prepared = worker.prepared
                elif calibrating:
                    prepared = standby.PreparedModels([], None, self._runtime)
                else:
                    prepared = self._prepare_models(
                        Path(workspace.name), settings.ort_threads, wait=not physical,
                        timeout=TIMEOUT + start_at - time.monotonic(),
                    )
                # Even the final build check can wait for the deployment lock.
                if physical and self._store.current(project) != build:
                    raise Refused("Select the current deployed build before using real hardware")
                return prepared

            prepared = self._prepare(finish_preparation, stream=stream)
            if physical:
                self._physical(request, project, build)
            self._close_monitor()
            if lifecycle is not None and not physical:
                if lifecycle.damping:
                    from .adapter import load_manifest
                    from .real.damping import require_damping
                    self._paired()
                    manifest = load_manifest(Path(workspace.name))
                    if manifest.lifecycle != lifecycle:
                        raise Refused("Damping profile changed since approval")
                    require_damping(manifest, self._device)
                lock = authority.device_lock()
                self._check_connection()
                seat = authority.acquire(lifecycle, authority.run_command, check=self._check_connection)
                self._check_connection()
            with self._lock:
                # Attach before spawning the host so even its first control is recorded.
                if not physical and hasattr(self._simulation, "set_timing"):
                    timing = hil_timing.HilTiming()
                    self._simulation.set_timing(timing)
                run = self._launch(deployed, workspace, seconds, timeout, number, physical,
                                   settings=settings, worker=worker, prepared=prepared)
                run.connection = self._connection
                for line in prepared.lines:
                    run.feed(line)
                if timing is not None:
                    run.timing = timing
                    run.next_timing_at = time.monotonic() + HIL_LOG_INTERVAL
                if seat is not None:
                    run.handoff, run.device_lock = seat, lock
                    run.record["lifecycle"] = seat.summary()
                self._run = run
                self._keep(run.record)
        except BaseException as exc:
            if timing is not None:
                self._simulation.set_timing(None)
            try:
                if seat is not None:
                    report = authority.release(seat, seat.lifecycle, authority.run_command)
                    if report.failed:
                        raise Refused(f"{exc}. {report.failed}") from exc
            finally:
                if lock is not None:
                    lock.close()
                workspace.cleanup()
            raise
        try:
            threading.Thread(target=self._watch, args=(run,), daemon=True).start()
        except RuntimeError:
            # Thread creation failed after Popen. Reap this host and finish
            # cleanup synchronously before accepting another request.
            if physical:
                run.process.stdin.close()
            else:
                run.process.kill()
            self._watch(run)
            raise
        return {"run": dict(run.record)}

    def _check_connection(self) -> None:
        if self._thread is None or not self._bus.is_current(self._connection):
            raise Refused("Start cancelled while waiting for control authority")
        if self._simulation is not None:
            self._simulation.check_ready()

    def _launch(
        self, deployed: dict, workspace: tempfile.TemporaryDirectory, seconds: float | None, timeout: float, number: int,
        physical, *, settings: ProjectSettings, prepared: standby.PreparedModels, worker=None,
    ) -> _Run:
        folder = Path(workspace.name)
        idle_marker = self._simulation.idle_marker() if self._simulation is not None else None
        simulation = self._simulation.status() if self._simulation is not None else None
        namespace = self._namespace
        log = open(self._runs / f"{number}.log", "w", encoding="utf-8")
        keyboard = None
        try:
            if physical and "calibration" in physical:
                cpus, note = [], None  # the sender's own sine: there is no policy process to place
            else:
                cpus, note = controller_cpus(settings.cpu_affinity, self._cpu_clusters)
            prefer = settings.cpu_affinity == "auto"
            env = _host_environment(ort_threads=settings.ort_threads)
            if prepared.bindings is not None:
                env["OMO_ACCELERATORS"] = selection_paths(prepared.bindings)
            runtime = prepared.runtime
            inference = {**runtime["inference"], "intra_op_threads": int(env["OMO_ORT_THREADS"])}
            with ExitStack() as stack:
                fds = ()
                if physical:
                    from .real.keyboard import KeyboardSender
                    from .real.monitor import command as live_command
                    from .real.monitor import heartbeat
                    self._paired()
                    options = {**physical, "generation": number}
                    options.pop("switch_choices", None)
                    if cpus:
                        options["policy_cpus"] = cpus
                        if prefer:
                            options["policy_prefer"] = True
                    if "calibration" not in physical:
                        keyboard = KeyboardSender()
                        reader = keyboard.reader.fileno()
                        if worker:
                            fds = stack.enter_context(worker.policy(reader))
                            options["warm_policy"] = fds
                        else:
                            fds = (reader,)
                            options["keyboard_fd"] = reader
                    command = live_command(folder, self._device, options)
                else:
                    if self._channel is not None:
                        fds = stack.enter_context(self._channel.attach(self._connection)) or ()
                    if worker:
                        process = worker.hil(*fds, seconds, timeout)
                    else:
                        command = self._command(folder, seconds, timeout)
                        if fds:
                            page_fd, channel_fd = fds
                            command = [*command, "--local-fd", str(channel_fd), "--page-fd", str(page_fd)]
                        command = controller_command(command, cpus, self._cpu_clusters, prefer=prefer)
                if physical or not worker:
                    process = subprocess.Popen(
                        command, pass_fds=fds, cwd=str(self._runs),
                        stdin=subprocess.PIPE if physical else subprocess.DEVNULL,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        text=True, encoding="utf-8", errors="replace", bufsize=1, env=env,
                    )
                if keyboard is not None:
                    keyboard.reader.close()
                if physical:
                    heartbeat(process)
        except OSError as error:
            if worker:
                worker.stop()
            if keyboard is not None:
                keyboard.close()
            log.close()
            raise Refused(f"cannot start the control host: {error}") from error
        except BaseException:
            if worker:
                worker.stop()
            if keyboard is not None:
                keyboard.close()
            log.close()
            raise
        record = {
            "id": number,
            "project": deployed["project"]["id"],
            "name": deployed["project"]["name"],
            "build_id": deployed["build_id"],
            "project_digest": deployed["project_digest"],
            "seconds": seconds,
            "state": "running",
            "mode": "real" if physical else "simulation",
            **({"stream": physical["stream"], "calibration": physical.get("calibration"),
                "stop_mode": physical["stop_mode"]} if physical else {}),
            **({"start_motion": physical["start_motion"]} if physical and "start_motion" in physical else {}),
            "namespace": namespace,
            "version": __version__,
            "runtime": {**runtime, "inference": inference},
            "ros": self._ros,
            "simulation": simulation,
            **({"rgb_preview": True} if not physical and self._channel is not None else {}),
            "pid": process.pid,
            "started_at": time.time(),
        }
        run = _Run(record, process, log, workspace, idle_marker)
        if note:
            run.feed(note)
        run.keyboard = keyboard
        if physical and "switch_choices" in physical:
            run.motion_choices = physical["switch_choices"]
            run.record["motion_switch"] = True
        run.worker = worker
        if worker:
            run.feed(f"omo-standby: ready compute process {worker.process.pid}")
            if cpus and hasattr(os, "sched_getaffinity"):
                with suppress(OSError):
                    actual = os.sched_getaffinity(worker.process.pid)
                    if set(cpus) != actual:
                        run.feed(f"omo-affinity: compute process on CPUs {sorted(actual)}, requested {cpus}")
        return run

    def _next_run_number(self) -> int:
        numbers = [0]
        for meta in self._runs.glob("*.json"):
            if meta.stem.isdigit():
                numbers.append(int(meta.stem))
        with self._lock:
            if self._last is not None:
                numbers.append(self._last["id"])
        return max(numbers) + 1

    def _preview(self, request):
        from .preview import read

        self._paired()
        run = self._hil_run(request)
        sensor = request.get("sensor")
        if not isinstance(sensor, str) or not sensor or len(sensor.encode()) > 256 or "\n" in sensor:
            raise Refused("Expected an RGB sensor ID")
        if not run.record.get("rgb_preview") or run.connection != self._connection:
            raise Refused("No RGB preview for this connection")
        folder = run.worker.folder if run.worker else run.workspace.name
        try:
            return read(folder, sensor)
        except (OSError, ValueError) as exc:
            raise Refused(f"RGB preview unavailable: {exc}") from exc

    def _hil_run(self, request):
        project, build = _build(request)
        number = request.get("run_id")
        with self._lock:
            run = self._run
            if (run is None or run.exited.is_set() or run.ended_by is not None
                    or type(number) is not int or number != run.record["id"]
                    or project != run.record["project"] or build != run.record["build_id"]):
                raise Refused("the requested controller is not running")
        return run

    def _reset(self, request: dict) -> dict:
        run = self._hil_run(request)
        number = run.record["id"]
        if run.record["mode"] == "real":
            raise Refused("Stop the real controller before resetting")
        if self._channel is None:
            raise Refused("in-place reset requires a managed HIL service")
        # The live project keeps its workspace, process and device lock.
        self._channel.request_reset(self._connection)
        return {"run_id": number}

    def _stop(self, request: dict) -> dict:
        with self._lock:
            run = self._run
        if run is None:
            return {"run": self._last}
        explicit = request.get("user_stop") is True
        if explicit:
            self._paired()
            if (run.record["mode"] != "real" or run.connection != self._connection
                    or type(request.get("run_id")) is not int or request["run_id"] != run.record["id"]
                    or request.get("stream") != run.record["stream"]):
                raise Refused("Stop does not match the current device session")
        return {"run": self._end(run, "page", user_stop=explicit)}

    def _end(self, run: _Run, by: str, *, user_stop=False) -> dict:
        """End a run: its process is interrupted — as Ctrl-C would — and
        given time to end by that; terminated, then killed, if it does not."""
        if not run.exited.is_set():
            run.ended_by = by
        if run.record["mode"] == "real":
            # Let the supervised sender finish on_stop under the device lock.
            if user_stop:
                from .real.monitor import heartbeat
                heartbeat(run.process, user_stop=True)
            run.process.stdin.close()
            run.done.wait()
            return run.record
        try:
            run.process.send_signal(signal.SIGINT)
            if not run.exited.wait(INTERRUPT_S):
                run.forced = True
                self._force(run)
        except OSError:
            pass  # gone already: its record is being written
        run.done.wait(None if run.handoff is not None else KILL_S + 1)
        return run.record

    def _force(self, run: _Run) -> None:
        """Terminate a run, and kill it if even that does not end it."""
        try:
            run.process.terminate()
            if not run.exited.wait(TERMINATE_S):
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

    def _finish_hil(self, run, ended, result):
        """Only the keeper owns on_stop. A host result is about simulation only."""
        seat = run.handoff
        try:
            if seat.lifecycle.on_stop:
                with self._lock:
                    run.record = {**run.record, "restoring": True}
                with suppress(Exception):
                    self._run_event(run, "run.restoring")

            def damping(step):
                from .real.damping import run_hil_damping
                # Remote HIL confirms STOP now and releases the simulator on
                # the next reset. Its released flag says nothing about this lock.
                if (ended not in ("finished", "stopped") or run.ended_by not in (None, "page")
                        or run.forced or result["stop_confirmed"] is not True
                        or self._thread is None or not self._bus.paired_browser(run.connection)):
                    raise AuthorityError("no confirmed HIL end on the paired connection, damping not sent")
                return run_hil_damping(Path(run.workspace.name), self._device, seat.lifecycle, _host_environment())

            return authority.release(seat, seat.lifecycle, authority.run_command, damping=damping)
        finally:
            run.device_lock.close()

    def _watch(self, run: _Run) -> None:
        """Record output and completion for every run. For a timed run the
        watchdog expires independently of the host's output or startup."""
        overdue = None
        if run.record["seconds"] is not None and run.process.poll() is None:
            left = run.record["started_at"] + self._grace + run.record["seconds"] - time.time()
            overdue = threading.Timer(max(0.0, left), self._overdue, args=(run,))
            overdue.daemon = True
            try:
                overdue.start()
            except RuntimeError:
                run.process.kill()
        assert run.process.stdout is not None
        physical = run.record["mode"] == "real"
        with suppress(OSError):
            for line in run.process.stdout:
                if physical and line.startswith(robot_sample.PREFIX):
                    with suppress(Exception):
                        data = robot_sample.body(line)
                        if run.motion_choices:
                            telemetry = robot_sample.head(data)[0].get("telemetry", {})
                            status = telemetry.get("motion_status")
                            if status:
                                with self._lock:
                                    old = run.record.get("motion_status")
                                    if not old or (status["seq"] >= old["seq"] and status["frame"] > old["frame"]):
                                        run.motion_tick = telemetry["drive_tick"]
                                        run.record = {**run.record, "motion_status": status}
                        self._stream_frame(run.connection, robot_sample.frame(run.record["stream"], data))
                    continue
                if physical and line.strip() == "omo-restoring":
                    run.record = {**run.record, "restoring": True}
                    with suppress(Exception):
                        self._run_event(run, "run.restoring")
                    continue
                run.feed(line.rstrip("\n"))
        code = run.process.wait()
        run.exited.set()
        if physical and run.worker:
            # The sender has exited. Its sockets are closed. A wedged computation
            # cannot hold up release or survive into the next generation.
            job = run.worker.job
            if not job.done.wait(.5) or job.code:
                run.worker.stop()
        if run.keyboard is not None:
            run.keyboard.close()
        if overdue is not None:
            overdue.cancel()
        if self._channel is not None and not physical:
            # The controller is gone: its channel ends here, and the page link is the
            # service's again — from what the controller handed back — before the
            # page is asked for the idle marker below. What it recorded of the run's
            # timings comes back with it.
            with suppress(OSError):
                self._channel.disconnect()
        if run.timing is not None:
            self._simulation.set_timing(None)
        ended = _how_it_ended(run, code)
        result = {"stop_confirmed": None, "released": None}
        for _, line in reversed(run.tail()):
            if line.startswith("omo-result: "):
                try:
                    report = json.loads(line[len("omo-result: "):])
                except (ValueError, RecursionError):
                    continue
                if isinstance(report, dict):
                    for key in result:
                        if isinstance(report.get(key), bool):
                            result[key] = report[key]
                    if physical and isinstance(report.get("lifecycle"), dict):
                        result["lifecycle"] = report["lifecycle"]
                        lifecycle = result["lifecycle"]
                        if (code == 0 and run.record.get("stop_mode") == "driver_stop"
                                and report.get("on_stop_completed") is True
                                and result["stop_confirmed"] is False and result["released"] is True
                                and type(lifecycle.get("on_stop")) is int and lifecycle["on_stop"] >= 0
                                and "failed" in lifecycle and lifecycle["failed"] is None
                                and not report.get("damping_sent") and not report.get("cancelled_before_control")):
                            result["on_stop_completed"] = True
                    if physical and result["stop_confirmed"] is False and result["released"] is False:
                        if report.get("damping_sent") is True:
                            if run.record.get("stop_mode") == "damping":
                                result["damping_sent"] = True
                        elif report.get("control_output") in ("not_attempted", "unconfirmed"):
                            result["control_output"] = report["control_output"]
                    if (physical and code == 0 and run.record.get("stop_mode") == "damping"
                            and result["stop_confirmed"] is False and result["released"] is True):
                        damped = report.get("damping_sent") is True
                        cancelled = report.get("cancelled_before_control") is True
                        if damped != cancelled:
                            result["damping_sent" if damped else "cancelled_before_control"] = True
                    break
        if (not physical and self._simulation is not None and ended in ("finished", "stopped")
                and result["stop_confirmed"] is None):
            # During startup the process may exit before issuing anything.
            # This is cancellation, never a fabricated STOP acknowledgement.
            if (ended == "stopped" and run.ended_by == "page" and run.idle_marker is not None
                    and self._simulation.idle_marker() == run.idle_marker):
                result["cancelled_before_control"] = True
            else:
                result["stop_confirmed"] = False
        reason = _why(run, ended, code)
        if not physical and result["stop_confirmed"] is False:
            ended = "failed"
            reason = "simulation stop unconfirmed"
        elif physical:
            if (not result["released"] or not (result["stop_confirmed"] or result.get("damping_sent")
                                                or result.get("on_stop_completed")
                                                or result.get("cancelled_before_control"))):
                ended = "failed"
                if result.get("control_output") == "not_attempted":
                    reason = reason or "Run failed before the first control publication."
                elif result.get("control_output") == "unconfirmed":
                    reason = ((reason + " ") if reason else "") + "First control publication and device stop unconfirmed."
                else:
                    reason = (reason or "") + " Device stop or on_stop not confirmed."
            elif ended == "finished" and run.ended_by:
                ended = "stopped"
        if run.handoff is not None:
            handoff = self._finish_hil(run, ended, result)
            result["lifecycle"] = run.handoff.summary()
            if run.handoff.damping_sent:
                result["damping_sent"] = True
            if handoff.failed:
                ended = "failed"
                reason = (f"{reason}. " if reason else "") + handoff.failed
        if run.timing is not None and run.timing.count:
            try:
                summary = run.timing.save(self._runs / f"{run.record['id']}.timing.csv")
                line = json.dumps(summary, allow_nan=False)
            except Exception as error:
                # Diagnostics must never change a STOP result or block the next run.
                summary = {"save_error": type(error).__name__}
                line = json.dumps(summary)
            result["hil_timing"] = summary
            run.feed("omo-timing: " + line)
        with suppress(OSError):
            run.log.close()
            run.workspace.cleanup()
        ended_at = time.time()
        # A new record, whole: a page reading the old one never sees it half changed.
        record = {
            **{key: value for key, value in run.record.items() if key != "restoring"},
            **result,
            "state": "ended",
            "ended": ended,
            "by": run.ended_by,
            "reason": reason,
            "exit_code": code if code >= 0 else None,
            "signal": -code if code < 0 else None,
            "ended_at": ended_at,
            "wall": round(ended_at - run.record["started_at"], 3),
            "lines": run.tail()[-8:],
        }
        if run.worker and (ended == "failed" or run.forced):
            run.worker.stop()
        with self._lock:
            if self._run is run:
                self._run = None
            self._last = record
            run.record = record
            self._keep(record)
        if self._control:
            self._control.release(self, run.connection)
        run.done.set()
        self._run_event(run, "run.ended")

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
            path = self._runs / f"{record['id']}.json"
            half = path.with_name(f"{path.name}.half")
            half.write_text(json.dumps(record), encoding="utf-8")
            os.replace(half, path)
            for old in self._runs.glob("*"):
                number = old.name[:-len(".timing.csv")] if old.name.endswith(".timing.csv") else old.stem
                if number.isdigit() and int(number) <= record["id"] - KEPT_RUNS:
                    old.unlink(missing_ok=True)
        except OSError:
            pass  # the record is told over the stream all the same

    def _recall(self) -> None:
        """The last run's record is what a page is told of the last run —
        here too, in a service that was started again since it ended."""
        records = [meta for meta in self._runs.glob("*.json") if meta.stem.isdigit()]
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
        for meta in self._runs.glob("*.json"):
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
            if "lifecycle" in record:
                record.update(reason="Service interrupted. Verify controller state on the board.")
            meta.write_text(json.dumps(record), encoding="utf-8")
