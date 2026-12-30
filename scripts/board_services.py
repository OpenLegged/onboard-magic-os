# OMO HIL board service manager
"""Manage one Linux user service for both SSH and private-network OMO connections.

Run preflight before install_release.py and install afterwards, using the same
Python. Preflight is read-only. An upgrade stops the running service through
systemd before changing its units. An unchanged installation stays running.
Stop omo-hil.target manually before changing the device ID or direct token.
Omitting --device keeps the stored ID. A failed stop leaves the old units
bound to their previous release even if current already points at the new one.
Installation preserves the target's login startup setting. Use start
--autostart to enable the target and user lingering for unattended startup;
connect --autostart does the same before it authorizes the browser, and never
authorizes it when that fails. Plain start and connect leave both settings
unchanged. Only connect grants temporary SSH browser access. Status and token
never start the controller or change its configuration. LAN and USB
connections use the direct token: botworld on a new board unless --token names
another. An installed token is kept across upgrades and replaced only when
--token names a different one. omo token shows it.
On a board with ROS the service loads the trusted setup.bash that --ros-setup
names: the ROS environment script the robot's own software loads, given by
absolute path. It is never looked for. Without the option an earlier record
is kept; with none the service starts without one, for web HIL.

A WebSocket upgrade reaches this script through the running OMO service after
BotLab uploaded a package. It runs in its own systemd unit, installs beside
the running release, restarts the service and restores the previous release
if any step fails. A package may also carry the board's NPU tools: they are
checked and put in place before the restart, and the previous ones put back
with the release.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import secrets
import shutil
import socket
import stat
import subprocess
import sys
import tarfile
import tempfile
import time
import zlib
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
# The installer's default, the operator's own or the random value an earlier
# installer generated. All of them must pass unquoted on a shell command line,
# which rules out shell syntax. Keep in step with omo.board_channel.read_token.
DIRECT_TOKEN = r"[A-Za-z0-9][A-Za-z0-9._+-]{0,127}"
DEFAULT_DIRECT_TOKEN = "botworld"
HEADER = "# OMO HIL board service manager\n"
PROC = Path("/proc")
ROS_RECORD = "ros.env"
# The NPU tools a package carries, as install_board.py packs them for ~/.omo/npu.
NPU_ARCHIVE = "npu.tar.gz"
RKNN = "2.5.0"
RKNN_RUNTIME = (
    f"https://raw.githubusercontent.com/airockchip/rknn-toolkit2/v{RKNN}/rknpu2/runtime/Linux/"
    "librknn_api/aarch64/librknnrt.so"
)
RKNN_RUNTIME_SHA256 = "4b6cc575bedf8952b13db4b1190fa3b3d2ac213f00be774ff6ccd19d651970c0"
_ONLINE_ORT_PACKAGES = {
    "tensorrt": "onnxruntime-gpu",
    "openvino": "onnxruntime-openvino",
    "qnn": "onnxruntime-qnn",
}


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


def reused(token: str | None, internal: str | None) -> bool:
    """The direct token is never the SSH credential, whole or behind the old prefix."""
    return internal is not None and token in (internal, "omo1." + internal)


def direct_token_option(value: str) -> str:
    """Validate --token before anything on the board is read or changed."""
    if not re.fullmatch(DIRECT_TOKEN, value):
        raise ValueError("Use 1-128 ASCII letters, digits or . _ + - as the direct token, "
                         "starting with a letter or digit")
    return value


def direct_token(path: Path, internal: str | None) -> str:
    match = re.fullmatch(rf"({DIRECT_TOKEN})\n?", read_private(path))
    if not match or reused(match[1], internal):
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


ROS_SCRIPT = 'source "$1" >&2 || exit 3; shift; exec "$@"'
ROS_PROBE = "from omo.ros.runtime import require_ros; require_ros()"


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
    source: str | None = None  # option, recorded or environment
    notes: list[str] = field(default_factory=list)


def ros_environment(root: Path, release: Path | None, option: str | None) -> RosEnvironment:
    """The script the operator named, the earlier record, or nothing.

    The robot's ROS environment is never looked for: whoever installs names its
    absolute path with --ros-setup, and an installation without the option keeps
    what an earlier one recorded. A variable the administrator already exports to
    user services is never overridden. A newly named script is tried with the
    installed interpreter, when the release is there: one that does not give OMO
    a ROS runtime is refused and nothing is changed."""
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
        ros.notes.append("OMO: no ROS environment is set. Web HIL works without one. When the board "
                         "has ROS, install again with --ros-setup followed by the absolute path of the "
                         "setup.bash the robot's software loads.")
    if release is not None and ros.source == "option" and (reason := ros_usable(release, ros.setup)):
        raise ValueError(f"ROS setup {ros.setup} gives this OMO no ROS runtime: {reason}")
    if ros.source == "option":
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


def unit_states(*names: str, timeout: int = 25) -> list[dict]:
    """systemctl show separates the requested units with a blank line."""
    properties = "LoadState,ActiveState,FragmentPath,DropInPaths,UnitFileState,MainPID,InvocationID,Wants"
    text = systemctl("show", *names, "--property=" + properties, timeout=timeout)
    return [dict(line.split("=", 1) for line in block.splitlines() if "=" in line)
            for block in text.strip().split("\n\n")]


def status(name: str, *, timeout: int = 25) -> dict:
    return unit_states(name, timeout=timeout)[0]


def linger_state() -> str:
    """An unavailable logind must not hide the service state in omo status."""
    try:
        result = subprocess.run(["loginctl", "show-user", str(os.getuid()), "--property=Linger"],
                                stdin=subprocess.DEVNULL, capture_output=True, text=True,
                                errors="replace", timeout=3)
    except (OSError, subprocess.TimeoutExpired):
        return "unknown"
    if result.returncode == 0 and result.stdout.strip() in ("Linger=yes", "Linger=no"):
        return result.stdout.strip().split("=")[1]
    return "unknown"


def enable_linger() -> None:
    # An unattended SSH session must never wait for a password. Only loginctl
    # may need privilege, and only for the UID that owns this installation.
    command = ["loginctl", "--no-ask-password", "enable-linger", str(os.getuid())]
    for argv in (command, ["sudo", "-n", *command]):
        try:
            result = subprocess.run(argv, stdin=subprocess.DEVNULL, capture_output=True, timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            break
        if result.returncode == 0 or os.getuid() == 0:
            break


def target_setting(target: dict) -> str:
    # An enabled target supplied by another installation or missing the
    # controller dependency does not establish that OMO will start at boot.
    if (target.get("LoadState") != "loaded" or target.get("DropInPaths")
            or target.get("FragmentPath") != str(Path.home() / ".config/systemd/user" / TARGET)
            or CONTROLLER not in target.get("Wants", "").split()):
        return "unknown"
    return target.get("UnitFileState") or "unknown"


def boot_settings(target: dict, *, enable: bool = False) -> None:
    """Report the effective boot setting. Verify both changes before claiming success."""
    setting = target_setting(target)
    if enable and setting not in ("enabled", "unknown"):
        systemctl("enable", TARGET)
        setting = target_setting(status(TARGET))
    linger = linger_state()
    if enable and setting == "enabled" and linger == "no":
        enable_linger()
        linger = linger_state()
    boot = "yes" if setting == "enabled" and linger == "yes" else "no"
    if "unknown" in (setting, linger):
        boot = "unknown"
    print(f"Linger: {linger}\n{TARGET}: {setting}\nBoot autostart: {boot}")
    if enable and setting != "enabled":
        raise ValueError(f"Could not persistently enable {TARGET}. Check systemctl --user is-enabled {TARGET}.")
    if enable and linger == "unknown":
        raise ValueError(f"Cannot verify lingering. Check loginctl show-user {os.getuid()} -p Linger "
                         "and retry omo start --autostart.")
    if enable and linger == "no":
        raise ValueError("OMO may stop after logout. Ask the board administrator to run "
                         f"'sudo loginctl enable-linger {os.getuid()}', then retry 'omo start --autostart'.")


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


def ready(*, invocation: str | None = None) -> bool:
    # Check the controller's listener without opening a browser lease.
    service = status(CONTROLLER)
    if invocation is not None and service.get("InvocationID") != invocation:
        return False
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


def stop_services() -> None:
    """Stop the running service and wait until it has exited, before anything is replaced.

    The stop job lets the controller finish its handoff (TimeoutStopSec in the unit). A stop
    that fails or does not finish raises: the caller has changed nothing yet."""
    try:
        systemctl("stop", TARGET, CONTROLLER, timeout=200)  # longer than TimeoutStopSec
    except (ValueError, subprocess.SubprocessError) as exc:
        raise ValueError(f"OMO could not be stopped: {exc} No unit was changed. "
                         f"Check systemctl --user status {TARGET} and retry the installation.") from exc
    # Stopping the target can return before its members finish stopping.
    deadline = time.monotonic() + 20
    while True:
        units = unit_states(TARGET, CONTROLLER)
        if len(units) != 2 or any(unit["ActiveState"] == "failed" for unit in units):
            raise ValueError("Cannot confirm a clean OMO stop. No unit was changed.")
        if all(unit["ActiveState"] == "inactive" and unit.get("MainPID", "0") == "0" for unit in units):
            return
        if time.monotonic() >= deadline:
            raise ValueError(f"OMO is still stopping. No unit was changed. "
                             f"Check systemctl --user status {TARGET} and retry the installation "
                             "once it stopped.")
        time.sleep(0.5)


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
    previous = None  # The device ID an earlier installation recorded
    if env.is_symlink() or env.exists():
        previous, internal = credentials(env)
        # --device names the ID this installation uses; omitted, the stored one.
        device = previous if device is None else device
    elif device is None and args.op == "install":
        device = "omo-" + secrets.token_hex(8)
    renamed = previous is not None and device != previous
    new_direct = not direct.exists() and not direct.is_symlink()
    stored = None if new_direct else direct_token(direct, internal)
    # --token names the direct token: a new board's, or a different one in place
    # of what an earlier installation left. Omitted, a new board gets the default
    # and an installed token is kept.
    chosen = None if args.token is None else direct_token_option(args.token)
    if reused(chosen, internal):
        raise ValueError("The direct token must differ from the SSH credential")
    replace = not new_direct and chosen is not None and chosen != stored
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
    active = sorted(name for name, state in states.items() if state == "active")
    # Automatic stop is limited to unit upgrades. Never change credentials
    # or identity under a running session, or take over a partial/legacy set.
    if active and (renamed or replace or set(active) != {TARGET, CONTROLLER}
                   or set(states.values()) != {"active"}):
        reason = f" and this installation changes the device ID from {previous} to {device}" if renamed else ""
        raise ValueError(f"OMO is active{reason}. Finish the session, run systemctl --user stop {TARGET} "
                         "and retry the installation.")
    stops = bool(active) and changed
    if stops and args.op == "install":
        stop_services()
    if not active or (stops and args.op == "install"):
        check_free(PORT)
    report = {"device": device, "gateway": ENDPOINT, "target": TARGET,
              "release": release.name, "changed": changed or need_link,
              "ros_setup": ros.setup, "ros_setup_source": ros.source,
              "active": active, "stops_service": stops,
              "previous_device": previous if renamed else None}
    if args.op == "preflight":
        return report
    if internal is None:
        token = secrets.token_urlsafe(32)
        atomic_write(env, f"# device={device}\nBOTLAB_HIL_GATEWAY_TOKEN={token}\n"
                     f"BOTLAB_HIL_TOKEN={token}\n", create=True)
    elif renamed:  # Stopped by hand above: the controller reads the ID when it starts.
        atomic_write(env, f"# device={device}\nBOTLAB_HIL_GATEWAY_TOKEN={internal}\n"
                     f"BOTLAB_HIL_TOKEN={internal}\n")
    if new_direct:
        atomic_write(direct, f"{chosen or DEFAULT_DIRECT_TOKEN}\n", create=True)
    elif replace:  # The service is stopped here: it reads the token when it next starts.
        atomic_write(direct, f"{chosen}\n")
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
    notes = list(ros.notes)
    # Never echo the token itself. The default needs no note: install_board.py names it.
    if stops:
        notes.append("OMO: the running OMO service was stopped for this installation. "
                     "Start it again with omo start on the board or step 2 from the computer.")
    if renamed:
        notes.append(f"OMO: device ID changed from {previous} to {device}. "
                     "Add the device again in BotLab with the new ID.")
    if replace:
        notes.append("OMO: direct token replaced with the one given with --token. "
                     "BotLab needs the new token for direct connections.")
    elif new_direct and chosen is not None:
        notes.append("OMO: direct connections use the token given with --token.")
    for note in notes:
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


def start_service(root: Path, *, autostart: bool = False) -> tuple[str, str, str]:
    """Serialize startup with installs and other connects, never the SSH session."""
    import fcntl

    with (root / ".install.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        device, internal = credentials(root / "board.env")
        direct = direct_token(root / "direct.token", internal)
        ensure_services(root, device)
        if autostart:
            if direct == DEFAULT_DIRECT_TOKEN:
                print("OMO: the default direct token is public. Use --token when installing "
                      "on a shared network.", file=sys.stderr)
            boot_settings(status(TARGET), enable=True)
        return device, internal, direct


def run_step(command: list, timeout: int | None = None) -> None:
    """One installer step. Keep its last line as the reason to show in BotLab."""
    result = subprocess.run([str(part) for part in command], stdout=sys.stderr, stderr=subprocess.PIPE,
                            text=True, timeout=timeout)
    sys.stderr.write(result.stderr)
    if result.returncode:
        lines = result.stderr.strip().splitlines()
        raise ValueError(lines[-1][-500:] if lines else f"{command[2]} exited with {result.returncode}")


def restart_release(root: Path, manager: Path) -> None:
    """Point the units at the current release with its own manager, then start it."""
    systemctl("stop", TARGET, CONTROLLER, timeout=200)  # longer than TimeoutStopSec
    run_step([sys.executable, "-I", manager, "install", "--root", root])
    # start reads the network helpers of the release it belongs to.
    run_step([installed_release(root) / "bin/python", "-I", root / "board_services.py",
              "start", "--root", root])


def wait_for_initialization(root: Path, *, timeout: float = 600) -> None:
    """Wait for the new management thread, without taking the browser's lease."""
    # A cold control loop can take minutes. Keep the short listener check in
    # ensure_services separate, including when restoring an older release.
    deadline = time.monotonic() + timeout
    release = installed_release(root).name
    while True:
        try:
            result = json.loads((root / "initialization.json").read_text(encoding="utf-8"))
        except FileNotFoundError:
            result = {}
        if not isinstance(result, dict):
            raise ValueError("Invalid OMO initialization record")
        service = status(CONTROLLER)
        if service["ActiveState"] != "active" or not service.get("InvocationID"):
            raise ValueError("OMO stopped during initialization")
        # Even reinstalling the same package starts a new systemd invocation.
        if result.get("invocation") == service["InvocationID"]:
            if result.get("release") != release:
                raise ValueError("OMO started a different release")
            if result.get("ready") is not True:
                raise ValueError(result.get("error") or "OMO initialization failed")
            if not ready(invocation=service["InvocationID"]):
                raise ValueError("OMO lost its listener during initialization")
            return
        if time.monotonic() >= deadline:
            raise ValueError("Timed out waiting for OMO control loop initialization")
        time.sleep(1)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def tree_sha256(folder: Path) -> str:
    """One digest for a tree of regular files: each file's digest and path, in path order.

    install_board.py computes the same from what it packed."""
    files = sorted((path.relative_to(folder).as_posix(), path)
                   for path in folder.rglob("*") if path.is_file())
    manifest = "".join(f"{sha256(path)}  {name}\n" for name, path in files)
    return hashlib.sha256(manifest.encode()).hexdigest()


def _within(name: str) -> bool:
    """A tar member's name that can only land inside the folder it is unpacked to."""
    return (bool(name) and "\\" not in name and "\x00" not in name and not name.startswith("/")
            and all(part not in ("", ".", "..") for part in name.split("/")))


class NpuTools:
    """The accelerator tools or plugin wheels a package carries.

    Rockchip RKNN tools live in ``~/.omo/npu`` (legacy format-2 location). Other
    accelerator plugins live atomically under ``~/.omo/backends/<id>``.
    They are unpacked and checked beside the installed ones, put in place just
    before the service restarts on the new release, and the installed ones put
    back if that fails."""

    def __init__(self, package: Path, info: object) -> None:
        if (not isinstance(info, dict) or not isinstance(info.get("version"), str) or not info["version"]
                or not all(isinstance(info.get(key), str) and re.fullmatch(r"[0-9a-f]{64}", info[key])
                           for key in ("sha256", "tree_sha256"))):
            raise ValueError("The package does not say which NPU tools it carries")
        accelerator = info.get("accelerator", "rknn")
        if not isinstance(accelerator, str) or not re.fullmatch(r"[a-z][a-z0-9_-]{0,31}", accelerator):
            raise ValueError("The package carries an invalid accelerator id")
        self._info = info
        self._accelerator = accelerator
        self._archive = package / NPU_ARCHIVE
        home = Path.home() / ".omo"
        if accelerator == "rknn":
            self._live, self._staged, self._kept = home / "npu", home / "npu.new", home / "npu.old"
        else:
            backends = home / "backends"
            self._live = backends / accelerator
            self._staged = backends / f"{accelerator}.new"
            self._kept = backends / f"{accelerator}.old"
        self._checked = self._replaced = False

    def stage(self) -> None:
        """Unpack the tools and check them, unless the board already has this version."""
        try:
            if (self._live / "version").read_text(encoding="ascii") == self._info["version"]:
                print(f"OMO: NPU tools {self._info['version']} are already installed", file=sys.stderr)
                return
        except (OSError, UnicodeDecodeError):
            pass
        if sha256(self._archive) != self._info["sha256"]:
            raise ValueError("The NPU tools in the package are damaged")
        shutil.rmtree(self._staged, ignore_errors=True)
        self._staged.mkdir(mode=0o700, parents=True)
        seen = set()
        try:
            with tarfile.open(self._archive, "r|gz") as packed:
                for member in packed:
                    if not member.isfile() or not _within(member.name) or member.name in seen:
                        raise ValueError(f"Unexpected entry in the NPU tools: {member.name!r}")
                    seen.add(member.name)
                    target = self._staged / member.name
                    target.parent.mkdir(parents=True, exist_ok=True)
                    with packed.extractfile(member) as source, open(target, "wb") as out:
                        shutil.copyfileobj(source, out, 256 * 1024)
                    os.chmod(target, 0o755 if member.mode & 0o111 else 0o644)
        except (tarfile.TarError, EOFError, zlib.error) as error:
            raise ValueError("The NPU tools in the package are damaged") from error
        if (tree_sha256(self._staged) != self._info["tree_sha256"]
                or (self._staged / "version").read_text(encoding="ascii") != self._info["version"]):
            raise ValueError("The NPU tools in the package differ from their manifest")
        self._checked = True

    def switch(self) -> None:
        """Put the checked tools in place. The installed ones stay beside them until finish()."""
        if not self._checked:
            return
        self._live.parent.mkdir(parents=True, exist_ok=True)
        shutil.rmtree(self._kept, ignore_errors=True)
        kept = self._live.exists() or self._live.is_symlink()
        if kept:
            os.rename(self._live, self._kept)
        try:
            os.rename(self._staged, self._live)
        except OSError:
            if kept:
                os.rename(self._kept, self._live)
            raise
        self._replaced = True
        print(f"OMO: NPU tools {self._info['version']} installed", file=sys.stderr)

    def restore(self) -> None:
        """The tools the previous release was installed with, after the upgrade failed."""
        if self._replaced:
            self._replaced = False
            shutil.rmtree(self._live, ignore_errors=True)
            if self._kept.exists() or self._kept.is_symlink():
                os.rename(self._kept, self._live)

    def finish(self) -> None:
        """The upgrade succeeded: drop what was replaced, and the conversion failures
        remembered against it, so that the next start tries those models again."""
        if self._replaced:
            self._replaced = False
            shutil.rmtree(self._kept, ignore_errors=True)
            if self._accelerator == "rknn":
                for old in (self._live.parent / "accelerators").glob("*/*.failed"):
                    old.unlink()

    def discard(self) -> None:
        """What was unpacked and not put in place."""
        self._checked = False
        shutil.rmtree(self._staged, ignore_errors=True)


def upgrade(root: Path, package: Path, identifier: str) -> None:
    info = json.loads((package / "omo-upgrade.json").read_text(encoding="utf-8"))
    state = {"id": identifier, "revision": info["revision"]}
    npu = None

    def report(name: str, **details) -> None:
        atomic_write(root / "upgrade.json", json.dumps({**state, "state": name, **details}))

    try:
        before = installed_release(root)
        previous = package / "previous_services.py"
        previous.write_bytes((root / "board_services.py").read_bytes())
        install = [sys.executable, "-I", package / "install_release.py", "--root", root]
        pip, = (package / "wheels").glob("pip-*.whl")
        # NPU tools ride along from package format 2 on; none of them is in place before the restart.
        npu = NpuTools(package, info["npu"]) if "npu" in info else None
        restarting = False
        try:
            # The running service is pinned to its own release and stays up for this long step.
            run_step([*install, "install", package / info["wheel"], "--wheelhouse", package / "wheels",
                      "--pip", pip, "--sha256", info["sha256"],
                      "--wheelhouse-sha256", info["wheelhouse_sha256"]])
            if npu is not None:
                npu.stage()
            report("restarting")
            restarting = True
            if npu is not None:
                npu.switch()
            restart_release(root, package / "board_services.py")
            report("restarting", phase="initializing")
            wait_for_initialization(root)
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            if installed_release(root) != before:
                run_step([*install, "rollback"])
            if npu is not None:
                npu.restore()  # the previous release starts with the tools it was installed with
            if restarting:
                restart_release(root, previous)
            report("failed", error=str(exc), restored=True)
            raise
        if npu is not None:
            npu.finish()
        report("done")
    except (ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
        if json.loads((root / "upgrade.json").read_text(encoding="utf-8"))["state"] != "failed":
            report("failed", error=str(exc), restored=False)
        raise
    finally:
        if npu is not None:
            npu.discard()
        shutil.rmtree(package.parent, ignore_errors=True)


def _pip_python(root: Path) -> Path:
    """Prefer the active release venv's python (which always has pip), falling back to sys.executable."""
    try:
        release = installed_release(root)
    except (ValueError, OSError):
        release = None
    if release is not None:
        candidate = release / "bin" / "python"
        if candidate.is_file():
            return candidate
    return Path(sys.executable)


def _download_online_plugin(root: Path, accelerator: str, staged: Path) -> str:
    """Download and stage an online-installable accelerator plugin directly on the board."""
    major, minor = sys.version_info[:2]
    pip = [
        str(_pip_python(root)), "-m", "pip", "--disable-pip-version-check", "--no-input",
        "install", "--quiet", "--no-compile",
    ]
    if accelerator == "rknn":
        version = f"rknn {RKNN} python {major}.{minor}"
        run_step([*pip, "--only-binary=:all:", "--target", staged / "compiler",
                  f"rknn-toolkit2=={RKNN}", "setuptools<80"])
        run_step([*pip, "--only-binary=:all:", "--target", staged / "runtime",
                  f"rknn-toolkit-lite2=={RKNN}"])
        library = staged / "lib" / "librknnrt.so"
        library.parent.mkdir(parents=True, exist_ok=True)
        from urllib.request import urlopen
        with urlopen(RKNN_RUNTIME, timeout=90) as response, library.open("wb") as output:
            shutil.copyfileobj(response, output)
        if sha256(library) != RKNN_RUNTIME_SHA256:
            raise ValueError("Unexpected librknnrt.so contents")
        (staged / "version").write_text(version, encoding="ascii")
        return version
    package = _ONLINE_ORT_PACKAGES.get(accelerator)
    if package is not None:
        version = f"{accelerator} python {major}.{minor}"
        run_step([*pip, "--only-binary=:all:", "--target", staged / "site-packages", package])
        (staged / "version").write_text(version, encoding="ascii")
        return version
    raise ValueError(f"Accelerator {accelerator!r} does not support online installation")


def _install_plugin_archive(root: Path, url: str, expected_sha256: str, identifier: str) -> None:
    """Download a verified OMO upgrade archive (e.g. from GitHub Release) and run upgrade()."""
    if not url.startswith("https://"):
        raise ValueError("Plugin package URL must use https://")
    if not re.fullmatch(r"[0-9a-f]{64}", expected_sha256):
        raise ValueError("Plugin package sha256 must be a lower-case SHA-256 digest")
    folder = root / "upgrade"
    archive = folder / "package.tar"
    package = folder / "package"
    shutil.rmtree(folder, ignore_errors=True)
    folder.mkdir(mode=0o700, parents=True)
    try:
        from urllib.request import urlopen
        digest = hashlib.sha256()
        with urlopen(url, timeout=300) as response, archive.open("wb") as out:
            while True:
                chunk = response.read(256 * 1024)
                if not chunk:
                    break
                digest.update(chunk)
                out.write(chunk)
        if digest.hexdigest() != expected_sha256:
            raise ValueError("Downloaded plugin archive SHA-256 mismatch")
        package.mkdir(mode=0o700)
        with tarfile.open(archive, "r:") as packed:
            for member in packed:
                if not member.isfile() or not _within(member.name):
                    raise ValueError(f"Unexpected entry in plugin archive: {member.name!r}")
                target = package / member.name
                target.parent.mkdir(parents=True, exist_ok=True)
                with packed.extractfile(member) as source, target.open("wb") as out:
                    shutil.copyfileobj(source, out, 256 * 1024)
                os.chmod(target, 0o755 if member.mode & 0o111 else 0o644)
        archive.unlink(missing_ok=True)
        upgrade(root, package, identifier)
    except (ValueError, OSError, tarfile.TarError, subprocess.SubprocessError) as exc:
        state_path = root / "upgrade.json"
        existing = None
        if state_path.is_file():
            try:
                existing = json.loads(state_path.read_text(encoding="utf-8"))
            except (ValueError, OSError):
                existing = None
        if not isinstance(existing, dict) or existing.get("state") != "failed":
            atomic_write(
                state_path,
                json.dumps({"id": identifier, "revision": "plugin-archive", "state": "failed",
                            "error": str(exc), "restored": False}),
            )
        shutil.rmtree(folder, ignore_errors=True)
        raise


def install_plugin(
    root: Path,
    accelerator: str,
    identifier: str,
    *,
    url: str | None = None,
    expected_sha256: str | None = None,
) -> None:
    """Download an accelerator plugin on the board, switch it in atomically, and restart OMO."""
    if not re.fullmatch(r"[a-z][a-z0-9_-]{0,31}", accelerator):
        raise ValueError(f"Invalid accelerator id: {accelerator!r}")
    if url is not None or expected_sha256 is not None:
        if url is None or expected_sha256 is None:
            raise ValueError("Both --url and --sha256 are required together")
        _install_plugin_archive(root, url, expected_sha256, identifier)
        return
    state = {"id": identifier, "revision": f"plugin:{accelerator}"}

    def report(name: str, **details) -> None:
        atomic_write(root / "upgrade.json", json.dumps({**state, "state": name, **details}))

    home = Path.home() / ".omo"
    if accelerator == "rknn":
        live, staged, kept = home / "npu", home / "npu.new", home / "npu.old"
    else:
        backends = home / "backends"
        live = backends / accelerator
        staged = backends / f"{accelerator}.new"
        kept = backends / f"{accelerator}.old"

    replaced = False
    restarting = False
    try:
        shutil.rmtree(staged, ignore_errors=True)
        staged.mkdir(mode=0o700, parents=True)
        version = _download_online_plugin(root, accelerator, staged)
        report("restarting")
        restarting = True
        live.parent.mkdir(parents=True, exist_ok=True)
        shutil.rmtree(kept, ignore_errors=True)
        had_live = live.exists() or live.is_symlink()
        if had_live:
            os.rename(live, kept)
        try:
            os.rename(staged, live)
        except OSError:
            if had_live:
                os.rename(kept, live)
            raise
        replaced = True
        restart_release(root, root / "board_services.py")
        report("restarting", phase="initializing")
        wait_for_initialization(root)
        shutil.rmtree(kept, ignore_errors=True)
        if accelerator == "rknn":
            for old in (home / "accelerators").glob("*/*.failed"):
                old.unlink()
        print(f"OMO: plugin {version} installed", file=sys.stderr)
        report("done")
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        if replaced:
            shutil.rmtree(live, ignore_errors=True)
            if kept.exists() or kept.is_symlink():
                os.rename(kept, live)
        if restarting:
            try:
                restart_release(root, root / "board_services.py")
            except (ValueError, OSError, subprocess.SubprocessError):
                pass
        report("failed", error=str(exc), restored=replaced)
        raise
    finally:
        shutil.rmtree(staged, ignore_errors=True)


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


def start_board(root: Path, show_token: bool, autostart: bool) -> None:
    """Start or reuse the service without granting a browser an SSH session."""
    device, _, direct = start_service(root, autostart=autostart)
    print("OMO: running")
    connection_details(device)
    print(f"Direct token file: {root / 'direct.token'}")
    if show_token:  # Older setup guides use start --show-token.
        print(f"Direct token: {direct}")
    else:
        print("To view the direct token, run omo token.")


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
    service, target = unit_states(CONTROLLER, TARGET, timeout=3)
    if (service.get("LoadState") != "loaded" or service.get("DropInPaths")
            or service.get("FragmentPath") != str(path)):
        raise ValueError("Check the installed OMO controller unit and systemd user manager.")
    labels = {"active": "running", "inactive": "stopped", "failed": "failed",
              "activating": "starting", "deactivating": "stopping", "reloading": "reloading"}
    state = labels.get(service.get("ActiveState"), "unknown")
    print(f"OMO: {state}")
    boot_settings(target)
    connection_details(match[1])
    if ros:
        print(f"ROS environment: {ros}")
    if state in ("stopped", "failed"):
        print("Run omo start to bring the service online.")
    print("To view the direct token, run omo token.")


def show_board_token(root: Path) -> None:
    device, internal = credentials(root / "board.env")
    token = direct_token(root / "direct.token", internal)
    print(f"Device ID: {device}\nDirect token: {token}")


def connect_browser(root: Path, origin: str, *, autostart: bool = False) -> None:
    """Keep this SSH terminal and one device-specific browser grant alive together.

    With autostart, the service is started and the boot settings verified as omo start
    --autostart does, before the browser is authorized; a failure raises first."""
    from botlab.hil.gateway import valid_browser_origin
    from botlab.hil.wsstream import connect_gateway

    if not valid_browser_origin(origin):
        raise ValueError("Expected an exact HTTPS origin or loopback HTTP origin without a path")
    device, token, _ = start_service(root, autostart=autostart)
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
        cmd.add_argument("--device", help="Use this ID or keep the stored ID (random on first install). "
                                           "A different ID replaces the stored one; stop omo-hil.target first")
        cmd.add_argument("--ros-setup", help="ROS environment for the service: the absolute path of the "
                                             "setup.bash the robot's software loads. Pass it whenever the board "
                                             "has ROS; web HIL works without it. Omit to keep the one an earlier "
                                             "installation recorded")
        cmd.add_argument("--token", help="Direct token for LAN and USB connections: botworld on a first "
                                         "installation unless given here. 1-128 ASCII letters, digits or "
                                         ". _ + -, starting with a letter or digit. Omit to keep an installed "
                                         "token; a different value replaces it")
        if name == "preflight":
            cmd.add_argument("--sha256", required=True)
            cmd.add_argument("--wheelhouse-sha256", required=True)
    start = commands.add_parser("start", help="Start OMO as needed and list the board's connection details")
    start.add_argument("--root", type=Path, default=Path("~/.omo/runtime"))
    start.add_argument("--autostart", action="store_true",
                       help="Enable omo-hil.target and account lingering for startup without login. "
                            "May try sudo -n for loginctl enable-linger")
    start.add_argument("--show-token", action="store_true", help="Display the direct token")
    for name, help_text in (
        ("status", "Show service state and connection details without starting OMO"),
        ("token", "Show the existing direct token"),
    ):
        cmd = commands.add_parser(name, help=help_text)
        cmd.add_argument("--root", type=Path, default=Path("~/.omo/runtime"))
    cmd = commands.add_parser("upgrade", help="Install a package uploaded by BotLab. Used by the OMO service")
    cmd.add_argument("--root", type=Path, required=True)
    cmd.add_argument("--package", type=Path, required=True)
    cmd.add_argument("--id", required=True)
    plugin_cmd = commands.add_parser(
        "install-plugin", help="Download and install an accelerator plugin online. Used by the OMO service"
    )
    plugin_cmd.add_argument("--root", type=Path, required=True)
    plugin_cmd.add_argument("--accelerator", required=True)
    plugin_cmd.add_argument("--id", required=True)
    plugin_cmd.add_argument("--url", help="Optional HTTPS URL of a verified OMO plugin upgrade archive")
    plugin_cmd.add_argument("--sha256", help="Expected lower-case SHA-256 digest for --url")
    connect = commands.add_parser("connect", help="Start OMO as needed and authorize BotLab for this SSH session")
    connect.add_argument("--root", type=Path, default=Path("~/.omo/runtime"))
    connect.add_argument("--origin", required=True)
    connect.add_argument("--autostart", action="store_true",
                         help="Enable omo-hil.target and account lingering as omo start --autostart does, "
                              "before authorizing the origin. May try sudo -n for loginctl enable-linger")
    args = parser.parse_args(argv)
    try:
        root = args.root.expanduser().resolve()
        if args.op == "connect":
            try:
                connect_browser(root, args.origin, autostart=args.autostart)
            except KeyboardInterrupt:
                return 0
        elif args.op == "upgrade":
            upgrade(root, args.package.resolve(strict=True), args.id)
        elif args.op == "install-plugin":
            install_plugin(root, args.accelerator, args.id, url=args.url, expected_sha256=args.sha256)
        elif args.op == "start":
            start_board(root, args.show_token, args.autostart)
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
