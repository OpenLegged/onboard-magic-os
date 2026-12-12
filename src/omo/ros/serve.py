"""Run one generic BotLab simulation node, on ROS 2 or local PC streams."""

from __future__ import annotations

import json
import math
import os
import re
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


def _run_service(bus, wire, root, *, namespace, timeout, inspection, **options):
    simulation = WebSimulation(bus, wire, timeout=timeout)
    keeper = Keeper(
        wire, root, namespace=namespace, timeout=timeout, simulation=simulation,
        inspection=(lambda: _inspection(inspection)) if inspection else None, **options,
    )
    errors = []

    def spin():
        try:
            bus.spin_forever()
        except Exception as error:
            errors.append(error)
        finally:
            wire.close()

    keeper.start()
    thread = threading.Thread(target=spin, name="omo-simulation", daemon=True)
    thread.start()
    try:
        print(f"deployments and run records under {root}", flush=True)
        wire.spin_forever()
    except KeyboardInterrupt:
        pass
    finally:
        keeper.close()
        bus.close()
        thread.join()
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
) -> int:
    """Use a trusted, loopback-only byte pipe supplied by BotLab's paired agent."""
    if address[0] not in ("127.0.0.1", "localhost"):
        raise OmoError("management requires loopback; use the paired gateway or an SSH tunnel")
    if not re.fullmatch(r"/[a-zA-Z_][a-zA-Z0-9_]*(?:/[a-zA-Z_][a-zA-Z0-9_]*)*", namespace):
        raise OmoError("expected an absolute non-root ROS namespace")
    if not math.isfinite(timeout) or timeout <= 0:
        raise OmoError("timeout must be positive and finite")
    root = Path(root or DEFAULT_ROOT).expanduser().resolve()
    if not local:
        rclpy = require_ros()
    wire = WireBus()
    wire.listen("127.0.0.1", address[1])
    print(f"waiting for the adapter on 127.0.0.1:{wire.port}", flush=True)
    try:
        options = dict(namespace=namespace, timeout=timeout, inspection=inspection)
        if local:
            bus = WireBus()
            bus.listen("127.0.0.1", 0)

            def command(folder, seconds, wait):
                return [
                    sys.executable, "-u", "-c", _ORPHAN_GUARD,
                    sys.executable, "-u", "-m", "omo", "wire", "host", str(folder),
                    "--to", f"127.0.0.1:{bus.port}", *host_duration(seconds),
                    "--timeout", repr(wait),
                ]

            try:
                return _run_service(bus, wire, root, command=command, **options)
            finally:
                bus.close()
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
