"""Upgrade the installed OMO over the paired WebSocket connection.

The page sends one offline package, made by ``scripts/install_board.py --pack``.
This service only receives and checks it. ``board_services.py upgrade`` from the
package then installs it in a systemd unit of its own, because the installation
restarts this service, and restores the previous release if anything fails. Its
outcome is in ``upgrade.json``, which the restarted service reports.

From format 2 on, a package may also carry the board's NPU tools, for a board
whose ``status`` names them in the upgrade capability: the unit checks them and
puts them in place before the restart, and puts the previous ones back with the
release. An older OMO refuses such a package by its format, and never installs
OMO without the tools.

A paired browser can already deploy and run code as this user, so an upgrade
grants it nothing new.
"""
from __future__ import annotations

import base64
import binascii
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
from contextlib import suppress
from pathlib import Path

from .acceleration.auto import target
from .acceleration.hardware import ACCELERATOR_ID_RE, detect_accelerators, detect_board_name
from .manage import CHUNK, MAX_ARCHIVE, Refused, _read_archive

UNIT = "omo-upgrade.service"
MANIFEST = "omo-upgrade.json"
FORMAT = 1
#: Format 2 is format 1 plus the board's NPU tools in one compressed file. An OMO that
#: knows only format 1 refuses it by name, and never installs OMO without the tools.
NPU_FORMAT = 2
FORMATS = (FORMAT, NPU_FORMAT)
NPU_ARCHIVE = "npu.tar.gz"
HELPERS = ("install_release.py", "board_services.py")
_SHA256 = re.compile(r"[0-9a-f]{64}")


def _accelerators() -> list[dict]:
    """All accelerator plugins detected on this board for the current Python/architecture."""
    return detect_accelerators(machine=platform.machine(), python_version=sys.version_info[:3])


def _accelerator() -> str | None:
    """The primary inference plugin this board reports (first detected accelerator, if any)."""
    found = _accelerators()
    if found:
        return found[0]["id"]
    board = target() if platform.machine() == "aarch64" and sys.version_info[:2] <= (3, 12) else None
    return "rknn" if board is not None and board[0] == "rknn" else None


def installed() -> Upgrade | None:
    """The upgrader of a release the board installer manages, running as its service."""
    prefix = Path(sys.prefix).resolve()
    root = prefix.parent.parent
    if (prefix.parent.name != "releases" or not (prefix / "release.json").is_file()
            or not (root / "board_services.py").is_file() or not (root / "board.env").is_file()
            # Only systemd sets this. A release started by hand is not the service to replace.
            or not os.environ.get("INVOCATION_ID") or shutil.which("systemd-run") is None):
        return None
    return Upgrade(root)


def _libc() -> str | None:
    try:
        return os.confstr("CS_GNU_LIBC_VERSION")
    except (OSError, ValueError):
        return None


def _systemd(command: list[str], timeout: float) -> subprocess.CompletedProcess:
    try:
        return subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise Refused(f"systemd is not answering: {error}") from error


class Upgrade:
    """One upload at a time, all of it under the runtime root."""

    def __init__(self, root: Path) -> None:
        self._root = root
        self._folder = root / "upgrade"
        self._archive = self._folder / "package.tar"
        self._package = self._folder / "package"
        self._state = root / "upgrade.json"
        self._expected: tuple[int, str] | None = None

    def capability(self) -> dict:
        """What a package has to be built for, and which of its inference plugins it may carry."""
        board = detect_board_name(machine=platform.machine(), python_version=sys.version_info[:3])
        accelerators = _accelerators()
        primary = accelerators[0]["id"] if accelerators else None
        return {"version": FORMAT, "machine": platform.machine(),
                "python": list(sys.version_info[:3]), "libc": _libc(),
                **({"board": board} if board else {}),
                **({"accelerator": primary, "accelerators": accelerators} if accelerators else {})}

    def report_initialization(self, error: str | None) -> None:
        """Acknowledge startup to the installer. Only the installer writes the upgrade outcome."""
        result = {"invocation": os.environ["INVOCATION_ID"], "release": Path(sys.prefix).resolve().name,
                  "ready": error is None}
        if error is not None:
            result["error"] = error
        with tempfile.TemporaryDirectory(dir=self._root) as staging:
            path = Path(staging) / "initialization.json"
            path.write_text(json.dumps(result), encoding="utf-8")
            path.chmod(0o600)
            os.replace(path, self._root / path.name)

    def status(self) -> dict | None:
        """The last upgrade: ``installing``, ``restarting``, ``done`` or ``failed``."""
        try:
            state = json.loads(self._state.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return None
        if state["state"] in ("installing", "restarting") and not self._unit_active():
            # The unit may have written its outcome just before it ended.
            state = json.loads(self._state.read_text(encoding="utf-8"))
            if state["state"] in ("installing", "restarting"):
                state.pop("phase", None)
                state.update(state="failed", error="The upgrade was interrupted. Upgrade again.")
        return state

    @property
    def active(self) -> bool:
        state = self.status()
        return state is not None and state["state"] in ("installing", "restarting")

    def _unit_active(self) -> bool:
        answer = _systemd(["systemctl", "--user", "is-active", UNIT], 10).stdout.strip()
        return answer in ("active", "activating", "deactivating")

    def _idle(self) -> None:
        if self._unit_active():
            raise Refused("An OMO upgrade is in progress")

    def cancel(self) -> None:
        """Drop an upload. Never touch a package that is being installed."""
        if self._expected is not None:
            self._expected = None
            shutil.rmtree(self._folder, ignore_errors=True)

    def stage(self, request: dict) -> dict:
        size, digest = request.get("size"), request.get("sha256")
        if type(size) is not int or not 0 < size <= MAX_ARCHIVE:
            raise Refused(f"size must be 1 to {MAX_ARCHIVE} bytes")
        if not isinstance(digest, str) or not _SHA256.fullmatch(digest):
            raise Refused("sha256 must be a lower-case SHA-256 digest")
        self._idle()
        self._expected = None
        try:
            if self._folder.exists():
                shutil.rmtree(self._folder)
            self._folder.mkdir(mode=0o700)
            self._archive.touch(mode=0o600)
        except OSError as error:
            raise Refused(f"cannot store the upgrade: {error}") from error
        self._expected = size, digest
        return {"chunk": CHUNK}

    def put(self, request: dict) -> dict:
        if self._expected is None:
            raise Refused("no upgrade upload is open")
        if "_binary" in request:
            content = request["_binary"]
            if not isinstance(content, (bytes, bytearray)):
                raise Refused("invalid binary upgrade chunk")
        else:
            data = request.get("data")
            try:
                content = base64.b64decode(data, validate=True) if isinstance(data, str) else b""
            except (binascii.Error, ValueError) as error:
                raise Refused("invalid base64") from error
        received = self._archive.stat().st_size
        if (not 0 < len(content) <= CHUNK or request.get("offset") != received
                or received + len(content) > self._expected[0]):
            self.cancel()
            raise Refused("the upgrade upload is out of order")
        try:
            with self._archive.open("ab") as out:
                out.write(content)
        except OSError as error:
            self.cancel()
            raise Refused(f"cannot store the upgrade: {error}") from error
        return {"received": received + len(content)}

    def install(self) -> dict:
        if self._expected is None:
            raise Refused("no upgrade upload is open")
        self._idle()
        size, digest = self._expected
        try:
            manifest = self._unpack(size, digest)
            state = {"id": digest, "state": "installing", "revision": manifest["revision"]}
            self._write(state)
            started = _systemd(
                ["systemd-run", "--user", "--quiet", "--collect", f"--unit={UNIT}",
                 "--description=OMO upgrade", "--property=UMask=0077",
                 # The base interpreter: releases are keyed by its ABI, and neither
                 # release's own environment may be in use while both are switched.
                 str(Path(sys.executable).resolve()), "-I", str(self._package / "board_services.py"),
                 "upgrade", "--root", str(self._root), "--package", str(self._package), "--id", digest], 30)
            if started.returncode:
                self._write({**state, "state": "failed", "error": "systemd refused the upgrade"})
                raise Refused(f"cannot start the upgrade: {started.stderr.strip()[-500:]}")
        except BaseException:
            self.cancel()
            raise
        self._expected = None  # the upgrade unit owns the package now
        return {"upgrade": state}

    def install_plugin(self, request: dict) -> dict:
        """Download and install an accelerator plugin directly on the board over the network.

        When ``url`` and ``sha256`` are supplied (for example a GitHub Release package), the
        board fetches that verified upgrade archive directly; otherwise it installs via pip.
        """
        accelerator = request.get("accelerator")
        if not isinstance(accelerator, str) or not ACCELERATOR_ID_RE.fullmatch(accelerator):
            raise Refused("accelerator must be a valid accelerator id")
        url = request.get("url")
        expected_sha256 = request.get("sha256")
        if url is not None or expected_sha256 is not None:
            if not isinstance(url, str) or not url.startswith("https://") or any(ch.isspace() for ch in url):
                raise Refused("plugin package url must be an https:// URL")
            if not isinstance(expected_sha256, str) or not _SHA256.fullmatch(expected_sha256):
                raise Refused("plugin package sha256 must be a lower-case SHA-256 digest")
        detected = {entry["id"]: entry for entry in _accelerators()}
        entry = detected.get(accelerator)
        if entry is None:
            raise Refused(f"this board does not report accelerator {accelerator!r}")
        if url is None and entry.get("online_install") is False:
            raise Refused(
                f"accelerator {accelerator!r} cannot be installed online; use an offline upgrade package"
            )
        self._idle()
        self.cancel()
        digest = (
            expected_sha256
            if expected_sha256 is not None
            else hashlib.sha256(f"plugin:{accelerator}:{os.urandom(16).hex()}".encode()).hexdigest()
        )
        state = {"id": digest, "state": "installing", "revision": f"plugin:{accelerator}"}
        self._folder.mkdir(mode=0o700, exist_ok=True)
        self._write(state)
        command = [
            "systemd-run", "--user", "--quiet", "--collect", f"--unit={UNIT}",
            "--description=OMO plugin install", "--property=UMask=0077",
            str(Path(sys.executable).resolve()), "-I", str(self._root / "board_services.py"),
            "install-plugin", "--root", str(self._root), "--accelerator", accelerator, "--id", digest,
        ]
        if url is not None and expected_sha256 is not None:
            command.extend(["--url", url, "--sha256", expected_sha256])
        started = _systemd(command, 30)
        if started.returncode:
            self._write({**state, "state": "failed", "error": "systemd refused the plugin install"})
            raise Refused(f"cannot start the plugin install: {started.stderr.strip()[-500:]}")
        return {"upgrade": state}

    def _write(self, state: dict) -> None:
        staged = self._folder / "state.json"
        staged.write_text(json.dumps(state), encoding="utf-8")
        os.replace(staged, self._state)

    def _unpack(self, size: int, digest: str) -> dict:
        actual = hashlib.sha256()
        with self._archive.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                actual.update(block)
            if stream.tell() != size or actual.hexdigest() != digest:
                raise Refused("the upgrade upload is incomplete or damaged")
            stream.seek(0)
            self._package.mkdir(mode=0o700)
            files = _read_archive(stream, self._package)
        with suppress(OSError):
            self._archive.unlink()
        if MANIFEST not in files or not set(HELPERS).issubset(files):
            raise Refused("this is not an OMO upgrade package")
        try:
            manifest = json.loads((self._package / MANIFEST).read_text(encoding="utf-8"))
            fields = {key: manifest[key] for key in ("format", "revision", "machine", "python", "wheel")}
            digests = manifest["sha256"], manifest["wheelhouse_sha256"]
        except (ValueError, KeyError, TypeError) as error:
            raise Refused("this is not an OMO upgrade package") from error
        if type(fields["format"]) is not int or fields["format"] not in FORMATS:
            raise Refused(f"unsupported upgrade package format {fields['format']!r}")
        if (not isinstance(fields["revision"], str) or fields["wheel"] not in files
                or not all(isinstance(item, str) and _SHA256.fullmatch(item) for item in digests)):
            raise Refused("this is not an OMO upgrade package")
        here = platform.machine(), list(sys.version_info[:2])
        if (fields["machine"], fields["python"]) != here:
            raise Refused(f"this package is for {fields['machine']} with Python {fields['python']}, "
                          f"the board is {here[0]} with Python {here[1]}")
        if fields["format"] == NPU_FORMAT:
            self._check_npu(manifest, files)
        return manifest

    def _check_npu(self, manifest: dict, files: list[str]) -> None:
        """A package with accelerator tools says what they are, can install them, and matches a
        detected accelerator on this board. Older RKNN manifests omit ``npu.accelerator``."""
        npu = manifest.get("npu")
        if (not isinstance(npu, dict) or NPU_ARCHIVE not in files
                or not isinstance(npu.get("version"), str) or not npu["version"]
                or not all(isinstance(npu.get(key), str) and _SHA256.fullmatch(npu.get(key, ""))
                           for key in ("sha256", "tree_sha256"))):
            raise Refused("this is not an OMO upgrade package: its NPU tools are not described")
        accelerator = npu.get("accelerator", "rknn")
        if not isinstance(accelerator, str) or not ACCELERATOR_ID_RE.fullmatch(accelerator):
            raise Refused("this is not an OMO upgrade package: its accelerator id is invalid")
        # The package's own board_services.py installs them. One from a release that predates
        # the tools would install OMO, drop them and report success.
        if f'NPU_ARCHIVE = "{NPU_ARCHIVE}"'.encode() not in (self._package / "board_services.py").read_bytes():
            raise Refused("this package carries NPU tools that its own installer cannot install")
        detected = {entry["id"] for entry in _accelerators()}
        if accelerator not in detected:
            if accelerator == "rknn":
                raise Refused("this package carries the Rockchip NPU tools, and the board has no Rockchip NPU")
            raise Refused(f"this package carries {accelerator} accelerator tools, and the board does not report {accelerator}")
