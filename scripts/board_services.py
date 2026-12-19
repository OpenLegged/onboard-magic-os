# OMO HIL board service manager
"""Manage one Linux user service for both SSH and private-network OMO connections.

Run preflight before install_release.py and install afterwards, using the same
Python. To upgrade a running installation, finish the session first, then run
systemctl --user stop omo-hil.target and repeat the installation. Installation
preserves the target's login startup setting. Use start on the board or connect
in an SSH terminal. Only connect grants temporary SSH browser access.
Status and token never start the controller or change its configuration.
Real-robot debugging needs the vendor messages, so the service loads one trusted
setup.bash first. --ros-setup names it; without it an earlier record is kept,
else a message workspace is taken: the one that processes on the board have
loaded, else the first in alphabetical order. The others are listed.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import secrets
import socket
import stat
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path

TARGET = "omo-hil.target"
CONTROLLER = "omo-hil-controller.service"
# Older installations ran the gateway and agent separately.
GATEWAY = "omo-hil-gateway.service"
AGENT = "omo-hil-agent.service"
PORT = 50060
ADDRESS = f"127.0.0.1:{PORT}"
ENDPOINT = f"ws://{ADDRESS}"
DEVICE = r"[A-Za-z0-9_][A-Za-z0-9_-]{0,63}"
HEADER = "# OMO HIL board service manager\n"
PROC = Path("/proc")
ROS_RECORD = "ros.env"
# Vendor workspaces are looked for below the home directory and here, and among the
# ones that processes on the board have loaded (loaded_workspaces).
ROS_ROOTS = (Path("/opt"),)


def digest(value: str) -> str:
    return hashlib.sha256(value.encode()).hexdigest()


def atomic_write(path: Path, data: str, *, create: bool = False) -> None:
    # The private staging directory and final file both exclude other users.
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        staged = Path(tmp) / path.name
        with staged.open("x", encoding="utf-8") as file:
            os.fchmod(file.fileno(), 0o600)
            file.write(data)
        if create:
            # Never replace an existing secret, even if a link appeared after preflight.
            os.link(staged, path)
        else:
            os.replace(staged, path)


@contextmanager
def _private(path: Path):
    # Validate the same descriptor we read. Don't follow symlinks or block on a FIFO.
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as file:
        metadata = os.fstat(file.fileno())
        if (not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.getuid()
                or stat.S_IMODE(metadata.st_mode) != 0o600 or metadata.st_nlink != 1):
            raise ValueError(f"Expected a private, owner-only 0600 file at {path}")
        yield file


def read_private(path: Path) -> str:
    with _private(path) as file:
        return file.read(1024).decode("ascii", errors="replace")


def credentials(path: Path) -> tuple[str, str]:
    match = re.fullmatch(
        rf"# device=({DEVICE})\nBOTLAB_HIL_GATEWAY_TOKEN=([A-Za-z0-9_-]{{43}})\nBOTLAB_HIL_TOKEN=\2\n",
        read_private(path),
    )
    if not match:
        raise ValueError(f"Invalid OMO credentials at {path}, refusing to replace them")
    return match.groups()


def direct_token(path: Path, internal: str | None) -> str:
    match = re.fullmatch(r"(omo1\.([A-Za-z0-9_-]{43}))\n?", read_private(path))
    if not match or match[2] == internal:
        raise ValueError(f"Invalid or reused OMO direct token at {path}, refusing to replace it")
    return match[1]


def recorded_ros(root: Path) -> str | None:
    """The environment script an earlier installation recorded for the service."""
    path = root / ROS_RECORD
    if not path.is_symlink() and not path.exists():
        return None
    with _private(path) as file:
        text = file.read(4097).decode("utf-8")
    match = re.fullmatch(r"OMO_ROS_SETUP=(.+)\n", text)
    if not match or not match[1].startswith("/") or not match[1].isprintable():
        raise ValueError(f"Invalid OMO ROS environment record at {path}, refusing to replace it")
    return match[1]


def ros_setup(value: str) -> str:
    """An operator-named script: absolute, free of control characters and present."""
    if not value.startswith("/") or not value.isprintable() or not Path(value).is_file():
        raise ValueError(f"ROS setup must be an existing absolute file path on the board: {value!r}")
    return value


def session_ros() -> str | None:
    """OMO_ROS_SETUP the administrator already exports to user services."""
    return next((line.partition("=")[2] for line in systemctl("show-environment").splitlines()
                 if line.startswith("OMO_ROS_SETUP=")), None)


_SPACES = ("install", "install_isolated", "devel")
_LAYOUTS = ("", "*/")  # merged: share/<package>; isolated: <package>/share/<package>
_MESSAGES = ("share/*/msg/*.msg", "share/*/srv/*.srv", "share/*/action/*.action",
             "lib/python3*/dist-packages/*/msg/*.py", "lib/python3*/site-packages/*/msg/*.py",
             "local/lib/python3*/dist-packages/*/msg/*.py")


def _dirs(path: Path) -> list[Path]:
    try:
        return sorted(child for child in path.iterdir()
                      if not child.name.startswith(".") and child.is_dir())
    except OSError:
        return []


def _defines_messages(space: Path) -> bool:
    return any(next(space.glob(layout + message), None) is not None
               for layout in _LAYOUTS for message in _MESSAGES)


def ros_workspaces(home: Path | None = None) -> list[str]:
    """One setup.bash per catkin or colcon workspace that defines messages.
    Two directory levels below the home directory and ROS_ROOTS are looked at."""
    home = Path.home() if home is None else home
    first = [*_dirs(home), *(child for root in ROS_ROOTS for child in _dirs(root))]
    setups = set()
    for workspace in [*first, *(grand for child in first for grand in _dirs(child))]:
        for name in _SPACES:  # An installed space wins over the devel space beside it.
            space = workspace / name
            if (space / "setup.bash").is_file() and _defines_messages(space):
                setups.add(str(space / "setup.bash"))
                break
    return sorted(setups)


_SHELLS = frozenset(("ash", "bash", "csh", "dash", "fish", "ksh", "sh", "tcsh", "zsh"))
_PREFIXES = ("CMAKE_PREFIX_PATH", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "ROS_PACKAGE_PATH")
ROS_BASE = Path("/opt/ros")  # the ROS installation itself: standard messages only


def _read(path: Path, limit: int) -> bytes:
    try:
        with path.open("rb") as file:
            return file.read(limit)
    except OSError:
        return b""  # another user's process, or one that just exited


def active_workspace(candidates: list[str]) -> str | None:
    """The candidate that processes on the board loaded last, or None when none is.

    Every readable process that is not a shell names the first candidate among
    its ROS prefix paths: the overlay sourced last comes first. A terminal's
    environment is left out. The candidate with the most processes wins; a tie
    keeps the alphabetical order."""
    roots = {}
    for setup in candidates:
        roots.setdefault(Path(setup).parent.parent.resolve(), setup)
    resolved: dict[str, Path | None] = {}

    def where(component: str) -> Path | None:
        if component not in resolved:
            try:
                resolved[component] = Path(component).resolve()
            except OSError:
                resolved[component] = None
        return resolved[component]

    votes: dict[str, int] = {}
    for pid in PROC.glob("[0-9]*"):
        if _read(pid / "comm", 64).strip().decode("ascii", errors="replace") in _SHELLS:
            continue
        names = dict(item.split("=", 1) for item in
                     _read(pid / "environ", 1 << 20).decode("utf-8", errors="replace").split("\0")
                     if "=" in item)
        for name in _PREFIXES:
            for component in names.get(name, "").split(":"):
                path = where(component)
                used = [setup for root, setup in roots.items()
                        if path is not None and (path == root or root in path.parents)]
                if used:
                    # The deepest workspace: an overlay built inside another one.
                    setup = max(used, key=lambda item: len(Path(item).parts))
                    votes[setup] = votes.get(setup, 0) + 1
                    break
            else:
                continue
            break
    if not votes:
        return None
    return min((setup for setup, count in votes.items() if count == max(votes.values())),
               key=candidates.index)


def _process_environments():
    """What every readable process that is not a shell was started with."""
    for pid in PROC.glob("[0-9]*"):
        if _read(pid / "comm", 64).strip().decode("ascii", errors="replace") in _SHELLS:
            continue
        yield dict(item.split("=", 1) for item in
                   _read(pid / "environ", 1 << 20).decode("utf-8", errors="replace").split("\0")
                   if "=" in item)


def loaded_workspaces() -> list[str]:
    """One setup.bash per result space with messages that processes on the board loaded,
    wherever the software needing it is installed.

    Each prefix in a process's ROS prefix paths was loaded from the result space that
    is the prefix itself or its nearest ancestor with a setup.bash. The ROS installation
    is left out: it carries only the standard messages, which the others include."""
    setups = set()
    for names in _process_environments():
        for name in _PREFIXES:
            for component in names.get(name, "").split(":"):
                if not component.startswith("/"):
                    continue
                prefix = Path(component)
                for space in [prefix, *list(prefix.parents)[:3]]:
                    if (space / "setup.bash").is_file():
                        if _defines_messages(space) and space.parent != ROS_BASE:
                            setups.add(str(space / "setup.bash"))
                        break
    return sorted(setups)


ROS_SCRIPT = 'source "$1" >&2 || exit 3; shift; exec "$@"'
# A workspace is taken for its messages: the ROS runtime and a message of the ROS
# installation must both load from that environment.
ROS_PROBE = ("from omo.ros.runtime import require_ros, ros_version; require_ros(); ros = ros_version(); "
             "import importlib; "
             "assert (importlib.import_module('rosidl_runtime_py.utilities').get_message('std_msgs/msg/String') "
             "if ros == 2 else importlib.import_module('roslib.message').get_message_class('std_msgs/String'))")


def ros_usable(release: Path, setup: str) -> str | None:
    """Why OMO's interpreter cannot load ROS from this environment, or None when it can."""
    try:
        done = subprocess.run(
            ["/bin/bash", "--noprofile", "--norc", "-c", ROS_SCRIPT, "omo-ros", setup,
             str(release / "bin/python"), "-c", ROS_PROBE],
            env={"PATH": "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin",
                 "HOME": str(Path.home()), "PYTHONNOUSERSITE": "1"},
            stdin=subprocess.DEVNULL, capture_output=True, text=True, errors="replace", timeout=180)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return str(exc) or "timed out"
    if not done.returncode:
        return None
    lines = [line.strip() for line in done.stderr.splitlines() if line.strip()]
    return (lines[-1] if lines else f"exit code {done.returncode}")[:300]


@dataclass
class RosEnvironment:
    """What the service loads before ROS, and where that choice came from."""

    previous: str | None  # recorded by an earlier installation
    setup: str | None = None
    source: str | None = None  # option, detected, recorded or environment
    in_use: bool = False  # a detected workspace that processes on the board have loaded
    candidates: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)


def ros_environment(root: Path, release: Path | None, option: str | None) -> RosEnvironment:
    """The operator's script, the earlier record, or a message workspace.

    With several workspaces the one that processes on the board have loaded is
    taken, else the first in alphabetical order, and the notes list the others.
    Workspaces are those below the home directory and ROS_ROOTS, and those that
    processes on the board have loaded wherever they are installed.
    A variable the administrator already exports to user services is never
    overridden. A new choice is tried with the installed interpreter, when the
    release is there: one the operator named must work, a detected one that
    does not give OMO a ROS runtime is skipped for the next."""
    ros = RosEnvironment(previous=recorded_ros(root))
    if option is not None:
        ros.setup, ros.source = ros_setup(option), "option"
    elif ros.previous is not None and Path(ros.previous).is_file():
        ros.setup, ros.source = ros.previous, "recorded"
        return ros
    elif session := session_ros():
        ros.source = "environment"
        ros.notes.append(f"OMO: ROS environment {session} is set for user sessions, not by the "
                         "installer, and was left unchanged. To keep it over reboots, install "
                         "again with --ros-setup.")
    else:
        if ros.previous is not None:
            ros.notes.append(f"OMO: the ROS environment recorded earlier, {ros.previous}, "
                             "no longer exists.")
        ros.candidates = sorted({*ros_workspaces(), *loaded_workspaces()})
        ros.setup, ros.source = (ros.candidates[0], "detected") if ros.candidates else (None, None)
        if len(ros.candidates) > 1 and (active := active_workspace(ros.candidates)):
            ros.setup, ros.in_use = active, True
    if release is not None and ros.source == "option":
        if reason := ros_usable(release, ros.setup):
            raise ValueError(f"ROS setup {ros.setup} gives this OMO no ROS runtime: {reason}")
    elif release is not None and ros.source == "detected":
        # The one in use first, then the alphabetical order.
        chosen = ros.setup
        for candidate in dict.fromkeys([chosen, *ros.candidates]):
            ros.setup = candidate
            if not (reason := ros_usable(release, candidate)):
                break
            ros.notes.append(f"OMO: ROS workspace {candidate} was skipped: {reason}")
        else:
            ros.notes.append("OMO: no ROS message workspace on the board gives this OMO a ROS "
                             "runtime, none was selected.")
            ros.setup = ros.source = None
        ros.in_use = ros.in_use and ros.setup == chosen
    if ros.source == "detected":
        ros.notes.append(f"OMO: ROS environment set to {ros.setup}, " + (
            "the only ROS message workspace found on the board."
            if len(ros.candidates) == 1 else
            ("the one in use on the board" if ros.in_use else "the first in alphabetical order")
            + ", among several found:\n  " + "\n  ".join(ros.candidates)
            + "\nTo use another one, install again with --ros-setup followed by its path."))
    elif ros.source == "option":
        ros.notes.append(f"OMO: ROS environment set to {ros.setup}.")
    return ros


def unit_files(root: Path, release: Path, device: str, ros: str | None = None) -> dict[str, str]:
    # Pin automatic restarts to the verified release even if current moves.
    command = [release / "bin/omo", "serve", "--device", device, "--listen", ADDRESS,
               "--root", Path.home() / "botlab", "--direct-token-file", root / "direct.token"]
    start = " ".join(json.dumps(str(part).replace("%", "%%").replace("$", "$$"), ensure_ascii=False)
                     for part in command)
    # The service sources this trusted script before ROS. It brings the vendor messages.
    environment = ["Environment=OMO_ROS_SETUP=" + json.dumps(ros.replace("%", "%%"), ensure_ascii=False)] if ros else []
    files = {
        TARGET: ("[Unit]\nDescription=OMO board services\n"
                 f"Wants={CONTROLLER}\n\n[Install]\nWantedBy=default.target\n"),
        CONTROLLER: "\n".join([
            "[Unit]", "Description=OMO board controller", f"PartOf={TARGET}", "",
            "[Service]", "Type=exec", "UMask=0077", "Environment=PYTHONNOUSERSITE=1",
            "EnvironmentFile=" + str(root / "board.env").replace("%", "%%"),
            *environment,
            "UnsetEnvironment=PYTHONPATH PYTHONHOME", "UnsetEnvironment=BOTLAB_HIL_TOKEN",
            # Let the keeper interrupt its host and finish any handoff before
            # systemd kills remaining processes in the service's cgroup.
            "KillMode=mixed", "TimeoutStopSec=3min",
            f"ExecStart={start}", "Restart=on-failure", "RestartSec=3", "",
        ]),
    }
    return {name: f"# OMO {digest(str(root))} {digest(body)}\n{body}" for name, body in files.items()}


def systemctl(*args: str, timeout: int = 25) -> str:
    result = subprocess.run(["systemctl", "--user", *args], capture_output=True,
                            text=True, timeout=timeout)
    if result.returncode and not (args[0] == "show" and "LoadState=not-found" in result.stdout):
        raise ValueError(f"systemctl --user {args[0]} failed. Check the systemd user manager.")
    return result.stdout


def status(name: str, *, timeout: int = 25) -> dict:
    properties = "LoadState,ActiveState,FragmentPath,DropInPaths,UnitFileState,MainPID"
    text = systemctl("show", name, "--property=" + properties, timeout=timeout)
    return dict(line.split("=", 1) for line in text.splitlines() if "=" in line)


def installed_release(root: Path) -> Path:
    release = (root / "current").resolve(strict=True)
    if (not (root / "current").is_symlink() or release.parent != root / "releases"
            or not (release / "release.json").is_file()
            or not os.access(release / "bin/omo", os.X_OK)):
        raise ValueError("Install a verified OMO release first")
    return release


def check_free(port: int) -> None:
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(("127.0.0.1", port))
        except OSError as exc:
            raise ValueError(f"Loopback port {port} unavailable, refusing to take over") from exc


def check_existing(storage: Path, device: str | None) -> None:
    for name in ("botlab-hil-gateway.service", f"botlab-agent-{digest(str(storage))[:12]}.service"):
        existing = status(name)
        if (existing["ActiveState"] not in ("inactive", "failed")
                or existing.get("UnitFileState", "").startswith("enabled")):
            raise ValueError(f"Existing {name} is enabled or running. Check it before migrating.")
    pid_file = storage / "agent/agent.pid"
    if pid_file.is_file():
        pid = pid_file.read_text().strip()
        if pid.isdecimal() and (PROC / pid).exists():
            raise ValueError("Existing BotLab provisioning Agent is running")
    # A manually launched outbound Agent can be retrying while the port is
    # free. Ignore our old managed service and never report process arguments.
    managed = status(AGENT).get("MainPID")
    for path in PROC.glob("[0-9]*/cmdline"):
        try:
            if path.parent.name == managed or path.stat().st_uid != os.getuid():
                continue
            argv = os.fsdecode(path.read_bytes()).split("\0")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if (not any(Path(arg).name == "botlab-agent" for arg in argv[:2])
                and "botlab.hil.agent" not in argv[:5]):
            continue
        options = [part for arg in argv for part in arg.split("=", 1)]
        if "connect" not in options and "--host" not in options:
            continue
        options.append("")
        root = Path(options[options.index("--root") + 1]).expanduser() if "--root" in options else storage
        if (not root.is_absolute() or root.resolve() == storage
                or ("--device" in options and options[options.index("--device") + 1] == device)):
            raise ValueError("Another BotLab Agent uses this device or storage. Stop it before migrating.")


def inspect_units(folder: Path, files: dict[str, str], env: Path) -> tuple[bool, dict[str, str], dict[str, str]]:
    changed = False
    states = {}
    retired = {}
    # Check ownership and activity of old units before removing either one.
    for name, expected in {**files, GATEWAY: None, AGENT: None}.items():
        path = folder / name
        current = status(name)
        if (path.is_symlink() or current.get("DropInPaths")
                or current.get("FragmentPath") not in (None, "", str(path))
                or current["LoadState"] not in ("loaded", "not-found")):
            raise ValueError(f"Conflicting systemd unit {name}")
        if path.exists():
            if not path.is_file():
                raise ValueError(f"Conflicting systemd unit {name}")
            actual = path.read_text(encoding="utf-8")
            marker, _, body = actual.partition("\n")
            if marker != f"# OMO {digest(str(env.parent))} {digest(body)}" or not env.exists():
                raise ValueError(f"Unmanaged unit or missing credentials for {name}")
            changed |= actual != expected or current["LoadState"] != "loaded"
            if expected is None:
                retired[name] = current.get("UnitFileState", "")
        elif (current["LoadState"] != "not-found" or current["ActiveState"] not in ("inactive", "failed")
              or current.get("UnitFileState", "").startswith("enabled")):
            raise ValueError(f"Conflicting systemd unit {name}")
        elif expected is None:
            continue
        else:
            changed = True
        states[name] = current["ActiveState"]
    return changed, states, retired


def ready() -> bool:
    # Check the controller's listener without opening a browser lease.
    service = status(CONTROLLER)
    pid = int(service.get("MainPID", "0"))
    if not pid or service["ActiveState"] != "active":
        return False
    rows = [line.split() for line in (PROC / "net/tcp").read_text().splitlines()[1:]]
    sockets = {f"socket:[{row[9]}]" for row in rows
               if row[1] == f"0100007F:{PORT:04X}" and row[3] == "0A"}
    try:
        return any(os.readlink(fd) in sockets for fd in (PROC / str(pid) / "fd").iterdir())
    except FileNotFoundError:
        return False  # short-lived fd or a process just restarted


def board_launcher(root: Path) -> Path | None:
    """Check the per-user entry point before changing releases. Never replace another CLI."""
    home = Path.home()
    if root != (home / ".omo/runtime").resolve():
        return None  # A custom root must not take over the default installation.
    launcher = home / ".local/bin/omo"
    for folder in (launcher.parent.parent, launcher.parent):
        if folder.is_symlink() or (folder.exists() and not folder.is_dir()):
            raise ValueError(f"Cannot install the OMO command in {folder}")
    if launcher.is_symlink():
        if os.readlink(launcher) == str(root / "current/bin/omo"):
            return launcher
    elif not launcher.exists():
        return launcher
    raise ValueError(f"An existing command occupies {launcher}. Move it before installing OMO.")


def manage(root: Path, args: argparse.Namespace) -> dict:
    env = root / "board.env"
    direct = root / "direct.token"
    entry = root / "board_services.py"
    storage = Path.home() / "botlab"
    folder = Path.home() / ".config/systemd/user"
    device = args.device
    if device is not None and not re.fullmatch(DEVICE, device):
        raise ValueError("Use 1-64 letters, digits, underscores or hyphens, with no leading hyphen")
    if not str(root).isprintable() or storage.is_symlink() or (root / "releases").is_symlink():
        raise ValueError("Invalid OMO runtime or BotLab storage path")
    if entry.is_symlink() or (entry.exists() and not entry.read_text().startswith(HEADER)):
        raise ValueError(f"Refusing to overwrite {entry}")
    launcher = board_launcher(root)
    need_link = launcher is not None and not launcher.is_symlink()
    internal = None
    if env.is_symlink() or env.exists():
        stored_device, internal = credentials(env)
        if device is not None and stored_device != device:
            raise ValueError("This board already has a different device ID")
        device = stored_device
    elif device is None and args.op == "install":
        device = "omo-" + secrets.token_hex(8)
    new_direct = not direct.exists() and not direct.is_symlink()
    if not new_direct:
        direct_token(direct, internal)
    if args.op == "preflight":
        if not all(re.fullmatch("[0-9a-f]{64}", h) for h in (args.sha256, args.wheelhouse_sha256)):
            raise ValueError("Expected lower-case SHA-256 digests")
        release = root / "releases" / digest(
            f"{sys.implementation.cache_tag}/{args.sha256}/{args.wheelhouse_sha256}")
    else:
        release = installed_release(root)
    check_existing(storage, device)
    # On a new board only install assigns an automatic ID. Preflight checks
    # for conflicts without publishing a temporary ID or writing any units.
    # It reports the ROS environment the same way; only install tries and records it.
    ros = ros_environment(root, None if args.op == "preflight" else release, args.ros_setup)
    files = unit_files(root, release, device or "", ros.setup)
    changed, states, retired = inspect_units(folder, files, env)
    changed |= new_direct
    for name, state in states.items():
        if state not in ("inactive", "active", "failed"):
            raise ValueError(f"{name} is transitioning. Retry when stable.")
    if "active" in states.values():
        if changed or set(states.values()) != {"active"}:
            raise ValueError(f"OMO is active. Finish the session, run systemctl --user stop {TARGET} "
                             "and retry the installation.")
    else:
        check_free(PORT)
    report = {"device": device, "gateway": ENDPOINT, "target": TARGET,
              "release": release.name, "changed": changed or need_link,
              "ros_setup": ros.setup, "ros_setup_source": ros.source, "ros_candidates": ros.candidates}
    if args.op == "preflight":
        return report
    if internal is None:
        token = secrets.token_urlsafe(32)
        atomic_write(env, f"# device={device}\nBOTLAB_HIL_GATEWAY_TOKEN={token}\n"
                     f"BOTLAB_HIL_TOKEN={token}\n", create=True)
    if new_direct:
        atomic_write(direct, f"omo1.{secrets.token_urlsafe(32)}\n", create=True)
    if ros.setup != ros.previous:
        record = root / ROS_RECORD
        if ros.setup is None:
            record.unlink()
        else:
            atomic_write(record, f"OMO_ROS_SETUP={ros.setup}\n", create=ros.previous is None)
    if changed:
        folder.mkdir(parents=True, exist_ok=True)
        for name, setting in retired.items():
            if setting.startswith("enabled"):
                runtime = ["--runtime"] if setting == "enabled-runtime" else []
                systemctl("disable", "--no-reload", *runtime, name)
        for name, body in files.items():
            atomic_write(folder / name, body)
        for name in retired:
            (folder / name).unlink()
        systemctl("daemon-reload")
    source = Path(__file__).read_text(encoding="utf-8")
    if not entry.exists() or entry.read_text(encoding="utf-8") != source:
        atomic_write(entry, source)
        report["changed"] = True
    if need_link:
        launcher.parent.mkdir(parents=True, exist_ok=True)
        launcher.symlink_to(root / "current/bin/omo")
    for note in ros.notes:
        print(note, file=sys.stderr)
    return {**report, "token_file": str(env), "direct_token_file": str(direct)}


def ensure_services(root: Path, device: str) -> None:
    files = unit_files(root, installed_release(root), device, recorded_ros(root))
    deadline = time.monotonic() + 20
    # Stopping the target can return before its members finish stopping.
    while True:
        changed, states, _ = inspect_units(Path.home() / ".config/systemd/user", files, root / "board.env")
        if changed:
            raise ValueError("OMO services do not match the installed release. Run step 1 again.")
        if set(states.values()) <= {"inactive", "failed", "active"}:
            break
        if time.monotonic() >= deadline:
            raise ValueError("OMO services are still changing state. Check the services and retry step 2.")
        time.sleep(0.5)
    missing = [name for name, state in states.items() if state != "active"]
    if missing:
        check_existing(Path.home() / "botlab", device)
        if CONTROLLER in missing:
            check_free(PORT)
        # An active target can have a stopped member. Start it explicitly.
        systemctl("start", *missing)
    while not ready():
        if time.monotonic() >= deadline:
            raise ValueError(f"OMO services are not ready. Check systemctl --user status {TARGET} "
                             f"{CONTROLLER}. No running services were stopped.")
        time.sleep(0.5)


def start_service(root: Path) -> tuple[str, str, str]:
    """Serialize startup with installs and other connects, never the SSH session."""
    import fcntl

    with (root / ".install.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        device, internal = credentials(root / "board.env")
        direct = direct_token(root / "direct.token", internal)
        ensure_services(root, device)
        return device, internal, direct


def connection_details(device: str) -> None:
    """Report network candidates even if the service is stopped or still starting."""
    from omo.network import private_addresses

    print(f"Device ID: {device}\nSSH gateway: {ENDPOINT}")
    try:
        addresses = private_addresses()
    except OSError:
        addresses = ()
    if addresses:
        print("Direct gateway candidates (choose an address reachable from the browser):")
        for host in addresses:
            print(f"  ws://{host}:{PORT}")
    else:
        print("No private LAN or USB address detected. Connect the network and run omo status.")


def require_terminal() -> None:
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        raise ValueError("Use omo token only in a private interactive terminal on the board")


def start_board(root: Path, show_token: bool) -> None:
    """Start or reuse the service without granting a browser an SSH session."""
    if show_token:
        require_terminal()
    device, _, direct = start_service(root)
    print("OMO: running")
    connection_details(device)
    print(f"Direct token file: {root / 'direct.token'}")
    if show_token:  # Older setup guides use start --show-token.
        print(f"Direct token: {direct}")
    else:
        print("To view the direct token, run omo token in a private terminal.")


def board_status(root: Path) -> None:
    """One systemd snapshot, without the install lock, a readiness wait or either credential."""
    # The generated controller command already contains the public device ID.
    # Check the whole unit before using that ID, without opening board.env.
    path = Path.home() / ".config/systemd/user" / CONTROLLER
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, encoding="utf-8") as file:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_nlink != 1:
            raise ValueError("Expected a user-owned OMO controller unit")
        unit = file.read(65536)
    match = re.search(rf' "--device" "({DEVICE})" ', unit)
    ros = recorded_ros(root)
    if not match or unit != unit_files(root, installed_release(root), match[1], ros)[CONTROLLER]:
        raise ValueError("OMO services do not match the installed release. Run step 1 again.")
    service = status(CONTROLLER, timeout=3)
    if (service.get("LoadState") != "loaded" or service.get("DropInPaths")
            or service.get("FragmentPath") != str(path)):
        raise ValueError("Check the installed OMO controller unit and systemd user manager.")
    labels = {"active": "running", "inactive": "stopped", "failed": "failed",
              "activating": "starting", "deactivating": "stopping", "reloading": "reloading"}
    state = labels.get(service.get("ActiveState"), "unknown")
    print(f"OMO: {state}")
    connection_details(match[1])
    if ros:
        print(f"ROS environment: {ros}")
    if state in ("stopped", "failed"):
        print("Run omo start to bring the service online.")
    print("To view the direct token, run omo token in a private terminal.")


def show_board_token(root: Path) -> None:
    require_terminal()
    device, internal = credentials(root / "board.env")
    token = direct_token(root / "direct.token", internal)
    print(f"Device ID: {device}\nDirect token: {token}")


def connect_browser(root: Path, origin: str) -> None:
    """Keep this SSH terminal and one device-specific browser grant alive together."""
    from botlab.hil.gateway import valid_browser_origin
    from botlab.hil.wsstream import connect_gateway

    if not valid_browser_origin(origin):
        raise ValueError("Expected an exact HTTPS origin or loopback HTTP origin without a path")
    device, token, _ = start_service(root)
    # The SSH command runs in OMO's installed venv. No secret crosses the
    # tunnel, and the browser cannot enroll an agent or grant another origin.
    authorized = False
    try:
        stream = connect_gateway(ENDPOINT, "session", device, token)
        try:
            stream.websocket.send(origin)
            if stream.websocket.recv(timeout=5) != "ready":
                raise ValueError("Unexpected gateway reply")
            authorized = True
            print(f"Device ID: {device}\nGateway: {ENDPOINT}\nBotLab: {origin}\n"
                  "Keep this SSH terminal open. Press Ctrl+C to disconnect.", flush=True)
            stream.websocket.recv()
        finally:
            stream.close()
    except Exception:
        # Do not echo server-supplied messages or authentication details.
        if authorized:
            raise ValueError("BotLab session ended. Run step 2 to reconnect.") from None
        raise ValueError("Could not authorize BotLab. Check the gateway and retry step 2.") from None
    raise ValueError("Unexpected gateway message. Run step 2 again.")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="op", required=True)
    for name in ("preflight", "install"):
        cmd = commands.add_parser(name)
        cmd.add_argument("--root", type=Path, default=Path("~/.omo/runtime"))
        cmd.add_argument("--device", help="Use this ID or keep the stored ID (random on first install)")
        cmd.add_argument("--ros-setup", help="ROS environment for the service: an absolute setup.bash "
                                             "path on the board. Keep the recorded one if omitted, or take "
                                             "the message workspace in use on the board, else the first in "
                                             "alphabetical order")
        if name == "preflight":
            cmd.add_argument("--sha256", required=True)
            cmd.add_argument("--wheelhouse-sha256", required=True)
    start = commands.add_parser("start", help="Start OMO as needed and list the board's connection details")
    start.add_argument("--root", type=Path, default=Path("~/.omo/runtime"))
    start.add_argument("--show-token", action="store_true", help="Display the direct token in a private terminal")
    for name, help_text in (
        ("status", "Show service state and connection details without starting OMO"),
        ("token", "Show the existing direct token in a private terminal"),
    ):
        cmd = commands.add_parser(name, help=help_text)
        cmd.add_argument("--root", type=Path, default=Path("~/.omo/runtime"))
    connect = commands.add_parser("connect", help="Start OMO as needed and authorize BotLab for this SSH session")
    connect.add_argument("--root", type=Path, default=Path("~/.omo/runtime"))
    connect.add_argument("--origin", required=True)
    args = parser.parse_args(argv)
    try:
        root = args.root.expanduser().resolve()
        if args.op == "connect":
            try:
                connect_browser(root, args.origin)
            except KeyboardInterrupt:
                return 0
        elif args.op == "start":
            start_board(root, args.show_token)
        elif args.op == "status":
            board_status(root)
        elif args.op == "token":
            show_board_token(root)
        elif args.op == "preflight":
            print(json.dumps(manage(root, args)))
        else:
            import fcntl

            with (root / ".install.lock").open("a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                print(json.dumps(manage(root, args)))
        return 0
    except (ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
        if args.op in ("connect", "start", "status", "token"):
            parser.exit(1, f"OMO: {exc}\n")
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
