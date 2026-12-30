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

from botlab.hil.protocol import MAX_FRAME_BYTES

from .._errors import OmoError
from ..affinity import hil_cpus
from ..manage import _ORPHAN_GUARD, DeviceControl, Keeper, host_duration
from ..upgrade import installed
from ..web_sim import WebSimulation
from ..wire import ws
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


def _gateway(device, port, root, wire, *, direct_token_file=None, second_wire=None):
    """Both authorized routes lead only to the OMO controller pipe."""
    from botlab.hil.gateway import Gateway

    from ..gateway import serve_controller
    from ..hil.gateway import make_server
    from ..local import PageStream

    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,63}", device):
        raise OmoError("invalid device ID")
    # The installer's internal credential. A terminal never generates one: LAN and USB
    # access is the encrypted listener below, with the installer's direct token.
    token = os.environ.pop("BOTLAB_HIL_GATEWAY_TOKEN", None)
    if not token:
        raise OmoError("the board gateway needs BOTLAB_HIL_GATEWAY_TOKEN")

    # Reserve a separate wire for each authenticated page, including the
    # handshake and any handoff to a controller. SSH keeps its single route.
    primary, secondary = threading.Lock(), threading.Lock()
    legacy = threading.Lock()

    def paired(stream, *, direct=False):
        second = not primary.acquire(blocking=False)
        if second and (not direct or second_wire is None or not secondary.acquire(blocking=False)):
            stream.websocket.close(1008, "device busy")
            return
        # An updated phone can join an older desktop or vice versa. Two
        # clients unaware of control_busy retain the old exclusive behaviour.
        old = False

        def admit(multi):
            nonlocal old
            if multi:
                return True
            old = legacy.acquire(blocking=False)
            return old

        try:
            serve_controller(stream, second_wire if second else wire, wrap=PageStream,
                             admit=admit, allow_sensor=not second)
        finally:
            if old:
                legacy.release()
            (secondary if second else primary).release()

    if direct_token_file is not None:
        from ..board_channel import private_server, read_token
        from ..network import MultiServer

        board_token = read_token(direct_token_file)
        # An earlier installer put the random value behind the omo1. prefix.
        if (secrets.compare_digest(board_token, token)
                or (board_token.startswith("omo1.") and secrets.compare_digest(board_token[5:], token))):
            raise OmoError("Board pairing and SSH credentials must differ")

    host = "127.0.0.1"
    gateway = Gateway(token, local=(device, paired))
    try:
        # OMO's own WebSocket on the loopback route too: a page on this route is
        # served the same direct link as one on LAN or USB, socket and all.
        server = make_server(gateway, host, port,
                             bind=lambda handler, host, port: ws.serve(handler, host, port, max_size=MAX_FRAME_BYTES))
    except OSError as error:
        raise OmoError(f"cannot listen on {host}:{port}: {error}") from error
    if direct_token_file is not None:
        actual_port = server.socket.getsockname()[1]

        def listen(ip):
            return private_server(ip, actual_port, board_token, device, lambda stream: paired(stream, direct=True))

        return MultiServer(server, listen)
    return server


def _run_service(bus, wire, root, *, namespace, timeout, inspection, device, port,
                 direct_token_file=None, **options):
    """The service behind ``omo serve``: the Keeper on the wire, a simulation
    endpoint beside it, and the gateway for a paired device.

    A paired device — with ROS on the board or without — runs every HIL
    controller over the direct page link (:mod:`omo.local`): the service hands
    the page's socket to the controller process for a run, and takes it back
    when the run ends; no control period travels over ROS topics or a relay.
    Without a device, ``bus`` is the simulation's ROS node and the Keeper
    starts ``omo ros host`` on it, as ``omo ros serve`` always did.
    """
    from ..local import LocalSimulation

    if bus is None:
        simulation = LocalSimulation(wire, timeout=timeout)
        options["channel"] = simulation
        options["preload"] = True
    else:
        simulation = WebSimulation(bus, wire, timeout=timeout)
    upgrade = installed() if device is not None else None
    control = DeviceControl(upgrade) if bus is None and device and direct_token_file else None
    common = dict(namespace=namespace, timeout=timeout, device=device, control=control,
                  inspection=(lambda: _inspection(inspection)) if inspection else None)
    keeper = Keeper(wire, root, simulation=simulation, upgrade=upgrade, **common, **options)
    # Only the first slot owns software upgrade staging and service preparation.
    second_wire = second_keeper = None
    if control is not None:
        second_wire = WireBus()
        other = LocalSimulation(second_wire, timeout=timeout)
        second_keeper = Keeper(second_wire, root, simulation=other, **common, **dict(options, channel=other))
    server = None
    if device is not None:
        server = _gateway(device, port, root, wire, direct_token_file=direct_token_file,
                          second_wire=second_wire)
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
        if second_keeper is not None:
            second_keeper.start(secondary=True)
        keeper.prepare()
        # systemd sends TERM to the local service. Follow the Ctrl-C path and
        # keep a second TERM from interrupting rollback or restoration. ROS
        # and embedding applications own their own signal handling.
        if bus is None and threading.current_thread() is threading.main_thread():
            previous = signal.signal(signal.SIGTERM, terminate)
        print(f"deployments and run records under {root}", flush=True)
        # The simulation can fail and close the listener as soon as it starts.
        if server is not None:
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
            if second_keeper is not None:
                second_keeper.close()
                second_wire.close()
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
    direct_token_file: Path | None = None,
) -> int:
    """Expose the controller on one authorized device or a local loopback pipe."""
    if direct_token_file is not None and not device:
        raise OmoError("--direct-token-file requires --device")
    # Management listens on loopback only. A LAN or USB address is served by the
    # encrypted listener that --direct-token-file adds, never by this gateway.
    if address[0] not in ("127.0.0.1", "localhost"):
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
                       device=device, port=address[1], direct_token_file=direct_token_file)

        def command(folder, seconds, wait):
            # The controller behind the paired service: the same whether the board has
            # ROS or not, for it speaks to the page directly and to nothing else.
            return [
                sys.executable, "-u", "-c", _ORPHAN_GUARD,
                sys.executable, "-u", "-m", "omo", "wire", "host", str(folder),
                *host_duration(seconds), "--timeout", repr(wait),
            ]

        if local:
            with hil_cpus() as clusters:
                return _run_service(None, wire, root, command=command, cpu_clusters=clusters, **options)
        # Only report a backend after require_ros() succeeded. Offline tools default to 2.
        options.update(ros=os.environ.get("ROS_DISTRO"), ros_version=ros_version())
        if device is not None:
            # The service keeps its ROS context — for the board's robot, its
            # lifecycle and its stop damping — but the HIL controller it starts
            # needs none: the page link is handed to it directly.
            with hil_cpus() as clusters, ros_session(managed=True):
                return _run_service(None, wire, root, command=command, cpu_clusters=clusters, **options)
        with simulation_bus("omo_web_sim", namespace) as bus:
            return _run_service(bus, wire, root, **options)
    finally:
        wire.close()
