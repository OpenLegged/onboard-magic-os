"""Run one generic BotLab simulation node, on ROS 2 or local PC streams."""

from __future__ import annotations

import json
import math
import os
import re
import signal
import sys
import threading
from pathlib import Path

from .._errors import OmoError
from ..bus import INFO, RECEIPT, STATE
from ..manage import _ORPHAN_GUARD, Keeper, host_duration
from ..web_sim import WebSimulation
from ..wire.bus import WireBus
from .bus import RosBus, require_ros

DEFAULT_ROOT = Path("~/botlab")  # Same project store as the paired HIL Agent.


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


def _gateway(device, port, root, wire):
    """Serve the paired page on this process, without dialing another agent."""
    from botlab.hil.agent import serve_stream
    from botlab.hil.backends import OnnxRuntimeBackend
    from botlab.hil.worker import WorkerBackend

    from ..hil.agent import BoardAgent
    from ..hil.gateway import BoardGateway, make_server

    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,63}", device):
        raise OmoError("invalid device ID")
    token = os.environ.pop("BOTLAB_HIL_GATEWAY_TOKEN", None)
    if not token:
        raise OmoError("the board gateway needs BOTLAB_HIL_GATEWAY_TOKEN")
    # botlab-python's describe() is an instance method; the instance is not
    # kept — the description is what lets the worker stay idle until a request.
    backend = WorkerBackend("onnxruntime", metadata=OnnxRuntimeBackend().describe())
    agent = BoardAgent(root / "cache" / "models", backend, root=root, pipes={"omo": wire.serve_peer})

    def paired(stream):
        try:
            serve_stream(agent, stream)
        finally:
            agent.disconnect(stream)

    try:
        return make_server(BoardGateway(token, local=(device, paired)), "127.0.0.1", port)
    except OSError as error:
        raise OmoError(f"cannot listen on 127.0.0.1:{port}: {error}") from error


def _run_service(bus, wire, root, *, namespace, timeout, inspection, device, port, managed_ros=False, **options):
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
        device=device,
        inspection=(lambda: _inspection(inspection)) if inspection else None, **options,
    )
    server = _gateway(device, port, root, wire) if device is not None else None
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
) -> int:
    """Expose a single paired device, or a loopback pipe for an external agent."""
    if address[0] not in ("127.0.0.1", "localhost"):
        raise OmoError("management requires loopback; use the paired gateway or an SSH tunnel")
    if not re.fullmatch(r"/[a-zA-Z_][a-zA-Z0-9_]*(?:/[a-zA-Z_][a-zA-Z0-9_]*)*", namespace):
        raise OmoError("expected an absolute non-root ROS namespace")
    if not math.isfinite(timeout) or timeout <= 0:
        raise OmoError("timeout must be positive and finite")
    root = Path(root or DEFAULT_ROOT).expanduser().resolve()
    if not local:
        from .runtime import include_system_packages
        include_system_packages()
        rclpy = require_ros()
    wire = WireBus()
    if device is None:
        wire.listen("127.0.0.1", address[1])
        print(f"waiting for the adapter on 127.0.0.1:{wire.port}", flush=True)
    try:
        options = dict(namespace=namespace, timeout=timeout, inspection=inspection,
                       device=device, port=address[1])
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
        if device is not None:
            from rclpy.signals import SignalHandlerOptions

            from ..local import hil_cpus

            # Restrict the simulation context to this computer. Device ROS
            # processes retain the board's own network and discovery settings.
            with hil_cpus():
                previous = os.environ.get("ROS_LOCALHOST_ONLY")
                os.environ["ROS_LOCALHOST_ONLY"] = "1"
                try:
                    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
                finally:
                    if previous is None:
                        os.environ.pop("ROS_LOCALHOST_ONLY")
                    else:
                        os.environ["ROS_LOCALHOST_ONLY"] = previous
                try:
                    return _run_service(None, wire, root, managed_ros=True, ros=os.environ.get("ROS_DISTRO"), **options)
                finally:
                    rclpy.try_shutdown()
        from rclpy.node import Node

        rclpy.init()
        node = Node("omo_web_sim")
        try:
            bus = RosBus(node, namespace, publish=(INFO, STATE, RECEIPT))
            return _run_service(bus, wire, root, ros=os.environ.get("ROS_DISTRO"), **options)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    finally:
        wire.close()
