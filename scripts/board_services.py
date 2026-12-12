# OMO HIL board service manager
"""Manage the Linux user's OMO web simulation services, with no ROS or robot output.

Run preflight before install_release.py and install afterwards, using the same
Python. To upgrade a running installation, finish the session first, then run
systemctl --user stop omo-hil.target and repeat the installation. Installation
leaves login startup settings alone. Use connect in the SSH terminal to start
missing services and grant temporary browser access.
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
from pathlib import Path

TARGET = "omo-hil.target"
CONTROLLER = "omo-hil-controller.service"
GATEWAY = "omo-hil-gateway.service"
AGENT = "omo-hil-agent.service"
ENDPOINT = "ws://127.0.0.1:50060"
DEVICE = r"[A-Za-z0-9_][A-Za-z0-9_-]{0,63}"
HEADER = "# OMO HIL board service manager\n"
PROC = Path("/proc")


def digest(value: str) -> str:
    return hashlib.sha256(value.encode()).hexdigest()


def atomic_write(path: Path, data: str) -> None:
    # The private staging directory and final file both exclude other users.
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        staged = Path(tmp) / path.name
        with staged.open("x", encoding="utf-8") as file:
            os.fchmod(file.fileno(), 0o600)
            file.write(data)
        os.replace(staged, path)


def credentials(path: Path) -> tuple[str, str]:
    metadata = path.lstat()
    if (not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.getuid()
            or stat.S_IMODE(metadata.st_mode) != 0o600 or metadata.st_nlink != 1):
        raise ValueError(f"Expected a private, owner-only 0600 file at {path}")
    match = re.fullmatch(
        rf"# device=({DEVICE})\nBOTLAB_HIL_GATEWAY_TOKEN=([A-Za-z0-9_-]{{43}})\nBOTLAB_HIL_TOKEN=\2\n",
        path.read_text(encoding="ascii", errors="replace"),
    )
    if not match:
        raise ValueError(f"Invalid OMO credentials at {path}, refusing to replace them")
    return match.groups()


def unit_files(root: Path, release: Path, device: str) -> dict[str, str]:
    # Pin all three processes to a single verified release even if current
    # moves later. A crash and automatic restart must not mix two releases.
    storage = Path.home() / "botlab"
    services = {
        CONTROLLER: ["omo", "serve", "--listen", "127.0.0.1:8766", "--root", storage],
        GATEWAY: ["botlab-hil-gateway", "--host", "127.0.0.1", "--port", "50060"],
        AGENT: ["botlab-agent", "connect", "--gateway", ENDPOINT, "--device", device,
                "--root", storage, "--pipe", "omo=127.0.0.1:8766"],
    }
    files = {TARGET: "[Unit]\nDescription=OMO web simulation\n"
             f"Wants={' '.join(services)}\n\n[Install]\nWantedBy=default.target\n"}
    for name, (binary, *args) in services.items():
        lines = ["[Unit]", f"Description=OMO web simulation ({name})", f"PartOf={TARGET}"]
        if name == AGENT:
            lines.append(f"After={CONTROLLER} {GATEWAY}")
        lines += ["", "[Service]", "Type=exec", "UMask=0077", "Environment=PYTHONNOUSERSITE=1",
                  "UnsetEnvironment=PYTHONPATH PYTHONHOME"]
        if name != AGENT:
            lines.append("UnsetEnvironment=BOTLAB_HIL_TOKEN")
        if name != GATEWAY:
            lines.append("UnsetEnvironment=BOTLAB_HIL_GATEWAY_TOKEN")
        if name != CONTROLLER:
            lines.append("EnvironmentFile=" + str(root / "board.env").replace("%", "%%"))
        command = [release / "bin" / binary, *args]
        lines.append("ExecStart=" + " ".join(
            json.dumps(str(part).replace("%", "%%").replace("$", "$$"), ensure_ascii=False)
            for part in command
        ))
        lines += ["Restart=on-failure", "RestartSec=3", ""]
        files[name] = "\n".join(lines)
    return {name: f"# OMO {digest(str(root))} {digest(body)}\n{body}" for name, body in files.items()}


def systemctl(*args: str) -> str:
    result = subprocess.run(["systemctl", "--user", *args], capture_output=True,
                            text=True, timeout=25)
    if result.returncode and not (args[0] == "show" and "LoadState=not-found" in result.stdout):
        raise ValueError(f"systemctl --user {args[0]} failed. Check the systemd user manager.")
    return result.stdout


def status(name: str) -> dict:
    properties = "LoadState,ActiveState,FragmentPath,DropInPaths,UnitFileState,MainPID"
    text = systemctl("show", name, "--property=" + properties)
    return dict(line.split("=", 1) for line in text.splitlines() if "=" in line)


def installed_release(root: Path) -> Path:
    release = (root / "current").resolve(strict=True)
    if (not (root / "current").is_symlink() or release.parent != root / "releases"
            or not (release / "release.json").is_file()
            or not all(os.access(release / "bin" / cmd, os.X_OK)
                       for cmd in ("omo", "botlab-hil-gateway", "botlab-agent"))):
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
    # A manually launched outbound Agent can be retrying while both ports
    # are free. Ignore our own service and never report process arguments.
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


def inspect_units(folder: Path, files: dict[str, str], env: Path) -> tuple[bool, dict[str, str]]:
    changed = False
    states = {}
    for name, expected in files.items():
        path = folder / name
        current = status(name)
        if (path.is_symlink() or current.get("DropInPaths")
                or current.get("FragmentPath") not in (None, "", str(path))
                or current["LoadState"] not in ("loaded", "not-found")):
            raise ValueError(f"Conflicting systemd unit {name}")
        if path.exists():
            actual = path.read_text(encoding="utf-8")
            marker, _, body = actual.partition("\n")
            if marker != f"# OMO {digest(str(env.parent))} {digest(body)}" or not env.exists():
                raise ValueError(f"Unmanaged unit or missing credentials for {name}")
            changed |= actual != expected or current["LoadState"] != "loaded"
        elif current["LoadState"] != "not-found":
            raise ValueError(f"Conflicting systemd unit {name}")
        else:
            changed = True
        states[name] = current["ActiveState"]
    return changed, states


def ready() -> bool:
    # Observe the owning processes without opening an HIL lease or sending
    # bytes to the controller. The agent dials out to the gateway.
    rows = [line.split() for line in (PROC / "net/tcp").read_text().splitlines()[1:]]
    for name, port, side, state in ((CONTROLLER, 8766, 1, "0A"), (GATEWAY, 50060, 1, "0A"),
                                    (AGENT, 50060, 2, "01")):
        pid = int(status(name).get("MainPID", "0"))
        sockets = {f"socket:[{row[9]}]" for row in rows
                   if row[side] == f"0100007F:{port:04X}" and row[3] == state}
        try:
            if not pid or not any(os.readlink(fd) in sockets for fd in (PROC / str(pid) / "fd").iterdir()):
                return False
        except FileNotFoundError:
            return False  # short-lived fd or a process just restarted
    return True


def manage(root: Path, args: argparse.Namespace) -> dict:
    env = root / "board.env"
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
    if env.is_symlink() or env.exists():
        stored_device, _ = credentials(env)
        if device is not None and stored_device != device:
            raise ValueError("This board already has a different device ID")
        device = stored_device
    elif device is None and args.op == "install":
        device = "omo-" + secrets.token_hex(8)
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
    files = unit_files(root, release, device or "")
    changed, states = inspect_units(folder, files, env)
    for name, state in states.items():
        if state not in ("inactive", "active", "failed"):
            raise ValueError(f"{name} is transitioning. Retry when stable.")
    if "active" in states.values():
        if changed or set(states.values()) != {"active"}:
            raise ValueError(f"OMO is active. Finish the session, run systemctl --user stop {TARGET} "
                             "and retry the installation.")
    else:
        check_free(8766)
        check_free(50060)
    report = {"device": device, "gateway": ENDPOINT, "target": TARGET,
              "release": release.name, "changed": changed}
    if args.op == "preflight":
        return report
    if not env.exists():
        token = secrets.token_urlsafe(32)
        atomic_write(env, f"# device={device}\nBOTLAB_HIL_GATEWAY_TOKEN={token}\n"
                     f"BOTLAB_HIL_TOKEN={token}\n")
    if changed:
        folder.mkdir(parents=True, exist_ok=True)
        for name, body in files.items():
            atomic_write(folder / name, body)
        systemctl("daemon-reload")
    source = Path(__file__).read_text(encoding="utf-8")
    if not entry.exists() or entry.read_text(encoding="utf-8") != source:
        atomic_write(entry, source)
        report["changed"] = True
    return report | {"token_file": str(env)}


def ensure_services(root: Path, device: str) -> None:
    files = unit_files(root, installed_release(root), device)
    deadline = time.monotonic() + 20
    # Stopping the target can return before its members finish stopping.
    while True:
        changed, states = inspect_units(Path.home() / ".config/systemd/user", files, root / "board.env")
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
            check_free(8766)
        if GATEWAY in missing:
            check_free(50060)
        # An active target can have a stopped member. Start it explicitly.
        systemctl("start", *missing)
    while not ready():
        if time.monotonic() >= deadline:
            raise ValueError(f"OMO services are not ready. Check systemctl --user status {TARGET} "
                             f"{CONTROLLER} {GATEWAY} {AGENT}. No running services were stopped.")
        time.sleep(0.5)


def connect_browser(root: Path, origin: str) -> None:
    """Keep this SSH terminal and one device-specific browser grant alive together."""
    import fcntl

    from botlab.hil.gateway import valid_browser_origin
    from botlab.hil.wsstream import connect_gateway

    if not valid_browser_origin(origin):
        raise ValueError("Expected an exact HTTPS origin or loopback HTTP origin without a path")
    # Serialize startup with installs and other connects, never the SSH session.
    with (root / ".install.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        device, token = credentials(root / "board.env")
        ensure_services(root, device)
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
        if name == "preflight":
            cmd.add_argument("--sha256", required=True)
            cmd.add_argument("--wheelhouse-sha256", required=True)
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
        elif args.op == "preflight":
            print(json.dumps(manage(root, args)))
        else:
            import fcntl

            with (root / ".install.lock").open("a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                print(json.dumps(manage(root, args)))
        return 0
    except (ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
        if args.op == "connect":
            parser.exit(1, f"OMO: {exc}\n")
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
