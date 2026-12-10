"""The ``omo`` command line interface, run as ``python -m omo``.

- ``omo adapter check [PATH]`` — load an adapter manifest and say whether it
  is complete. Fields the adapter author left ``null`` are listed as pending;
  the runtime does not start output with a pending manifest. The exit status
  is 0 when complete, 2 when fields are pending and 1 when the manifest is
  invalid.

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
