"""Run one generic BotLab simulation node on ROS 1, ROS 2 or local PC streams."""

from __future__ import annotations

import json
import math
import os
import re
import secrets
import signal
import sys
import threading
from pathlib import Path

from .._errors import OmoError
from ..manage import _ORPHAN_GUARD, Keeper, host_duration
from ..web_sim import WebSimulation
from ..wire.bus import WireBus
from .bus import require_ros, simulation_bus
from .runtime import ros_session, ros_version

DEFAULT_ROOT = Path("~/botlab")


def _inspection(path: Path) -> dict:
    """Publish a local read-only snapshot, never the operator's calibration or credentials."""
    if path.stat().st_size > 64 * 1024 * 1024:
        raise OmoError("inspection report exceeds 64 MiB")
    report = json.loads(path.read_text(encoding="utf-8"))
    if (not isinstance(report, dict) or report.get("action") != "inspect"
            or report.get("output_enabled") is not False
            or not isinstance(report.get("samples", []), list)):
        raise OmoError("expected an omo adapter inspect --json report")
    public = {key: report[key] for key in ("output_enabled", "graph_checked", "differences",
                                          "quality", "adapter", "endpoints") if key in report}
    public["sample_count"] = len(report.get("samples", []))
    public["captured_at"] = path.stat().st_mtime
    if len(json.dumps(public, allow_nan=False)) > 128 * 1024:
        raise OmoError("inspection summary exceeds 128 KiB")
    return public


def _gateway(device, port, root, wire, *, direct_host=None, direct_token_file=None):
    """Both authorized routes lead only to the OMO controller pipe."""
    from botlab.hil.gateway import Gateway

    from ..gateway import serve_controller
    from ..hil.gateway import make_server

    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,63}", device):
        raise OmoError("invalid device ID")
    direct = direct_host is not None
    token = os.environ.pop("BOTLAB_HIL_GATEWAY_TOKEN", None)
    generate = direct and token is None and sys.stdin.isatty() and sys.stderr.isatty()
    if generate:
        token = secrets.token_urlsafe(32)
    elif not token:
        raise OmoError("the board gateway needs BOTLAB_HIL_GATEWAY_TOKEN")

    # All interfaces feed one wire, including the HIL handshake before attach.
    # Lock after authentication and release only once the previous peer is gone.
    owner = threading.Lock()

    def paired(stream):
        if not owner.acquire(blocking=False):
            stream.websocket.close(1008, "device busy")
            return
        try:
            serve_controller(stream, wire)
        finally:
            owner.release()

    if direct_token_file is not None:
        from ..board_channel import private_server, read_token
        from ..network import MultiServer

        board_token = read_token(direct_token_file)
        # An earlier installer put the random value behind the omo1. prefix.
        if (secrets.compare_digest(board_token, token)
                or (board_token.startswith("omo1.") and secrets.compare_digest(board_token[5:], token))):
            raise OmoError("Board pairing and SSH credentials must differ")

    host = direct_host if direct else "127.0.0.1"
    gateway = Gateway(token, local=(device, paired), direct=direct)
    try:
        server = make_server(gateway, host, port)
    except OSError as error:
        raise OmoError(f"cannot listen on {host}:{port}: {error}") from error
    if direct:
        print("Direct access enables controller deployment and simulation over unencrypted WebSockets. "
              "Use a trusted, isolated network only.",
              file=sys.stderr, flush=True)
        print(f"Endpoint: ws://{host}:{server.socket.getsockname()[1]}", file=sys.stderr, flush=True)
        print(f"Device: {device}", file=sys.stderr, flush=True)
        if generate:
            print(f"Token: {token}", file=sys.stderr, flush=True)
    if direct_token_file is not None:
        actual_port = server.socket.getsockname()[1]
        return MultiServer(server, lambda ip: private_server(ip, actual_port, board_token, device, paired))
    return server


def _run_service(bus, wire, root, *, namespace, timeout, inspection, device, port,
                 managed_ros=False, direct_host=None, direct_token_file=None, **options):
    if managed_ros:
        from .managed import RosSimulation

        simulation = RosSimulation(wire, namespace, timeout)
        options["channel"] = simulation
    elif bus is None:
        from ..local import LocalSimulation

        simulation = LocalSimulation(wire, timeout=timeout)
        options["channel"] = simulation
    else:
        simulation = WebSimulation(bus, wire, timeout=timeout)
    keeper = Keeper(
        wire, root, namespace=namespace, timeout=timeout, simulation=simulation,
        device=device, simulation_only=direct_host is not None,
        inspection=(lambda: _inspection(inspection)) if inspection else None, **options,
    )
    server = None
    if device is not None:
        server = _gateway(device, port, root, wire, direct_host=direct_host, direct_token_file=direct_token_file)
    errors = []

    def spin():
        try:
            bus.spin_forever()
        except Exception as error:
            errors.append(error)
        finally:
            wire.close()
            if server is not None:
                server.shutdown()

    thread = threading.Thread(target=spin, name="omo-simulation", daemon=True) if bus is not None else None
    previous = None
    closing = False

    def terminate(*_):
        nonlocal closing
        if not closing:
            closing = True
            raise KeyboardInterrupt

    try:
        keeper.start()
        # systemd sends TERM to the local service. Follow the Ctrl-C path and
        # keep a second TERM from interrupting rollback or restoration. ROS
        # and embedding applications own their own signal handling.
        if bus is None and threading.current_thread() is threading.main_thread():
            previous = signal.signal(signal.SIGTERM, terminate)
        print(f"deployments and run records under {root}", flush=True)
        # The simulation can fail and close the listener as soon as it starts.
        if server is not None and direct_host is None:
            print(f"BotLab HIL gateway: ws://127.0.0.1:{server.socket.getsockname()[1]}", flush=True)
        if thread is not None:
            thread.start()
        if server is None:
            wire.spin_forever()
        else:
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        closing = True
        try:
            keeper.close()
            if bus is not None:
                bus.close()
            if thread is not None and thread.ident is not None:
                thread.join()
            elif server is not None:
                server.shutdown()
        finally:
            if previous is not None:
                signal.signal(signal.SIGTERM, previous)
    if errors:
        raise errors[0]
    return 0


def run(
    address: tuple[str, int],
    root: Path | None = None,
    *,
    namespace: str = "/omo",
    timeout: float = 5.0,
    local: bool = False,
    inspection: Path | None = None,
    device: str | None = None,
    direct: bool = False,
    direct_token_file: Path | None = None,
) -> int:
    """Expose the controller on one authorized device or a local loopback pipe."""
    if direct_token_file is not None and (not device or direct):
        raise OmoError("--direct-token-file requires --device and cannot be combined with legacy --direct")
    if direct:
        from botlab.hil.gateway import valid_direct_host

        if not device or not valid_direct_host(address[0]):
            raise OmoError("--direct requires --device and --listen with a private LAN or USB IPv4 address")
    elif address[0] not in ("127.0.0.1", "localhost"):
        raise OmoError("management requires loopback; use the paired gateway or an SSH tunnel")
    if not re.fullmatch(r"/[a-zA-Z_][a-zA-Z0-9_]*(?:/[a-zA-Z_][a-zA-Z0-9_]*)*", namespace):
        raise OmoError("expected an absolute non-root ROS namespace")
    if not math.isfinite(timeout) or timeout <= 0:
        raise OmoError("timeout must be positive and finite")
    root = Path(root or DEFAULT_ROOT).expanduser().resolve()
    if not local:
        require_ros()
    wire = WireBus()
    if device is None:
        wire.listen("127.0.0.1", address[1])
        print(f"waiting for the adapter on 127.0.0.1:{wire.port}", flush=True)
    try:
        options = dict(namespace=namespace, timeout=timeout, inspection=inspection,
                       device=device, port=address[1], direct_host=address[0] if direct else None,
                       direct_token_file=direct_token_file)
        if local:
            from ..local import hil_cpus

            def command(folder, seconds, wait):
                return [
                    sys.executable, "-u", "-c", _ORPHAN_GUARD,
                    sys.executable, "-u", "-m", "omo", "wire", "host", str(folder),
                    *host_duration(seconds), "--timeout", repr(wait),
                ]

            with hil_cpus():
                return _run_service(None, wire, root, command=command, **options)
        # Only report a backend after require_ros() succeeded. Offline tools default to 2.
        options.update(ros=os.environ.get("ROS_DISTRO"), ros_version=ros_version())
        if device is not None:
            from ..local import hil_cpus

            with hil_cpus(), ros_session(managed=True):
                return _run_service(None, wire, root, managed_ros=True, **options)
        with simulation_bus("omo_web_sim", namespace) as bus:
            return _run_service(bus, wire, root, **options)
    finally:
        wire.close()
