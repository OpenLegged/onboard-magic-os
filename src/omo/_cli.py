"""The ``omo`` command line interface, run as ``python -m omo``.

- ``omo adapter check [PATH]`` — load an adapter manifest and say whether it
  is complete. Fields the adapter author left ``null`` are listed as pending;
  the runtime does not start output with a pending manifest. The exit status
  is 0 when complete, 2 when fields are pending and 1 when the manifest is
  invalid.
- ``omo sim PROJECT --seconds N`` — run a BotLab project through the whole
  chain in simulation: control graph, typed command, MuJoCo adapter. The exit
  status is 0 when the run ended in standby and 1 when it faulted.
- ``omo ros sim PROJECT`` — the same MuJoCo adapter as a ROS 2 node, and
  ``omo ros host PROJECT --seconds N`` — the same control host driving it
  over ROS 2, from another process or another machine. Needs ROS 2.

Nothing here knows about a specific robot.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from ._errors import OmoError
from .adapter.manifest import load_manifest

_OPEN_FAILURES = (OmoError, RuntimeError, ValueError, FileNotFoundError)


def _cmd_adapter_check(args: argparse.Namespace) -> int:
    manifest = load_manifest(Path(args.path))
    if args.json:
        print(
            json.dumps(
                {
                    "adapter": manifest.document["adapter"],
                    "ready": manifest.ready,
                    "pending": list(manifest.pending),
                },
                indent=2,
            )
        )
    else:
        unknown = "(pending)"
        interface = manifest.document["adapter"]["interface_version"]
        print(
            f"adapter {manifest.id or unknown} {manifest.version or unknown} "
            f"(interface {unknown if interface is None else interface})"
        )
        print(f"ready: {'yes' if manifest.ready else 'no'}")
        for item in manifest.pending:
            print(f"pending: {item}")
    return 0 if manifest.ready else 2


def _describe(host) -> None:
    project, adapter = host.project, host.adapter
    print(
        f"{project.name}: {len(adapter.joints)} joints ({', '.join(adapter.joints)}), "
        f"control {project.control_hz} Hz, physics {project.physics_hz} Hz"
    )


def _print_summary(summary) -> None:
    print(
        f"ran {summary.seconds:g} s: {summary.steps} control steps, "
        f"{summary.accepted} commands accepted, {summary.rejected} refused"
    )
    print(f"host: {summary.state}" + (f" — {summary.reason}" if summary.reason else ""))
    print("joints: " + " ".join(f"{name}={value:+.6f}" for name, value in summary.joints.items()))


def _cmd_sim(args: argparse.Namespace) -> int:
    from .host import STANDBY, ControlHost

    try:
        with ControlHost(args.project) as host:
            _describe(host)
            summary = host.run(args.seconds)
    except _OPEN_FAILURES as error:
        return _error(error)
    _print_summary(summary)
    return 0 if summary.state == STANDBY else 1


def _cmd_ros_sim(args: argparse.Namespace) -> int:
    from .ros.sim import run

    try:
        return run(args.project, namespace=args.namespace, target_id=args.target_id)
    except _OPEN_FAILURES as error:
        return _error(error)


def _cmd_ros_host(args: argparse.Namespace) -> int:
    from .bus import COMMAND, RESET, STATE
    from .host import STANDBY, ControlHost
    from .remote import RemoteAdapter
    from .ros.bus import RosBus, require_ros

    rclpy = require_ros()
    from rclpy.node import Node

    rclpy.init()
    node = Node("omo_host")
    try:
        bus = RosBus(node, args.namespace, publish=(COMMAND, RESET))
        adapter = RemoteAdapter(bus, timeout_s=args.timeout)
        with ControlHost(args.project, adapter=adapter) as host:
            _describe(host)
            print(f"adapter: state on {bus.name(STATE)}, commands on {bus.name(COMMAND)}")
            summary = host.run(args.seconds)
    except _OPEN_FAILURES as error:
        return _error(error)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    _print_summary(summary)
    return 0 if summary.state == STANDBY else 1


def _error(error: BaseException) -> int:
    print(f"omo: error: {error}", file=sys.stderr)
    return 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="omo", description="Onboard Magic OS device runtime.")
    commands = parser.add_subparsers(dest="command", required=True)

    adapter = commands.add_parser("adapter", help="inspect model adapter packages")
    adapter_commands = adapter.add_subparsers(dest="adapter_command", required=True)
    check = adapter_commands.add_parser(
        "check", help="load an adapter manifest and list its pending fields"
    )
    check.add_argument("path", help="adapter package directory, or the manifest file")
    check.add_argument("--json", action="store_true", help="print a JSON document")
    check.set_defaults(func=_cmd_adapter_check)

    sim = commands.add_parser("sim", help="run a BotLab project through the chain in simulation")
    sim.add_argument("project", help="BotLab project directory")
    sim.add_argument(
        "--seconds", type=float, default=2.0, help="simulated time to run (default: 2)"
    )
    sim.set_defaults(func=_cmd_sim)

    ros = commands.add_parser("ros", help="run the chain over ROS 2, host and adapter apart")
    nodes = ros.add_subparsers(dest="ros_command", required=True)
    ros_sim = nodes.add_parser("sim", help="the MuJoCo adapter as a node: it owns the physics")
    ros_sim.add_argument("project", help="BotLab project directory")
    ros_sim.add_argument("--namespace", default="/omo", help="topic namespace (default: /omo)")
    ros_sim.add_argument(
        "--target-id", default="sim", help="the id the adapter answers to (default: sim)"
    )
    ros_sim.set_defaults(func=_cmd_ros_sim)
    ros_host = nodes.add_parser("host", help="the control host as a node: it drives the adapter")
    ros_host.add_argument("project", help="BotLab project directory, the same one")
    ros_host.add_argument("--seconds", type=float, default=2.0, help="time to run (default: 2)")
    ros_host.add_argument("--namespace", default="/omo", help="topic namespace (default: /omo)")
    ros_host.add_argument(
        "--timeout",
        type=float,
        default=1.0,
        help="seconds to wait for one answer from the adapter (default: 1)",
    )
    ros_host.set_defaults(func=_cmd_ros_host)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return args.func(args)
    except OmoError as error:
        return _error(error)


if __name__ == "__main__":
    raise SystemExit(main())
