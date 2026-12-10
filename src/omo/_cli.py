"""The ``omo`` command line interface, run as ``python -m omo``.

- ``omo adapter check [PATH]`` — load an adapter manifest and say whether it
  is complete. Fields the adapter author left ``null`` are listed as pending;
  the runtime does not start output with a pending manifest. The exit status
  is 0 when complete, 2 when fields are pending and 1 when the manifest is
  invalid.
- ``omo sim PROJECT --seconds N`` — run a BotLab project through the whole
  chain in simulation: control graph, typed command, MuJoCo adapter. The exit
  status is 0 when the run ended in standby and 1 when it faulted.

Nothing here knows about a specific robot.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from ._errors import OmoError
from .adapter.manifest import load_manifest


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


def _cmd_sim(args: argparse.Namespace) -> int:
    from .host import STANDBY, ControlHost

    try:
        with ControlHost(args.project) as host:
            project = host.project
            adapter = host.adapter
            print(
                f"{project.name}: {len(adapter.joints)} joints ({', '.join(adapter.joints)}), "
                f"control {project.control_hz} Hz, physics {project.physics_hz} Hz"
            )
            summary = host.run(args.seconds)
    except (OmoError, RuntimeError, ValueError, FileNotFoundError) as error:
        print(f"omo: error: {error}", file=sys.stderr)
        return 1
    print(
        f"ran {summary.seconds:g} s: {summary.steps} control steps, "
        f"{summary.accepted} commands accepted, {summary.rejected} refused"
    )
    print(f"host: {summary.state}" + (f" — {summary.reason}" if summary.reason else ""))
    print("joints: " + " ".join(f"{name}={value:+.6f}" for name, value in summary.joints.items()))
    return 0 if summary.state == STANDBY else 1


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
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return args.func(args)
    except OmoError as error:
        print(f"omo: error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
