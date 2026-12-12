"""List, read and replay real device data. This module has no output or ownership API."""

from __future__ import annotations

import json
import math
from dataclasses import asdict
from pathlib import Path

from .._errors import AdapterError, OmoError
from ..adapter.manifest import load_manifest, read_yaml
from .graph import describe
from .reader import read_ros
from .samples import map_recording


def register_cli(commands):
    for action, help_text in (
        ("list-io", "list expected endpoints offline"),
        ("inspect", "read the ROS graph and optionally sample inputs; never publish"),
        ("replay", "map a recording and optionally compute proposals offline"),
    ):
        parser = commands.add_parser(action, help=help_text)
        parser.add_argument("path", help="adapter package directory or YAML manifest")
        parser.add_argument("--json", action="store_true", help="emit a JSON report")
        if action == "inspect":
            parser.add_argument("--timeout", type=float, default=6.0,
                                help="discovery duration and separate sample timeout, in seconds")
            parser.add_argument("--samples", type=int, default=0, help="input pairs to capture")
        if action == "replay":
            parser.add_argument("recording", type=Path, help="JSON report from inspect --samples")
            parser.add_argument("--project", type=Path, help="trusted local project, offline only")
            parser.add_argument("--reference", type=Path, help="compare with an earlier replay JSON")
            parser.add_argument("--atol", type=float, default=0, help="absolute comparison tolerance")
        if action != "list-io":
            parser.add_argument("--device-id", required=action == "replay")
            parser.add_argument("--calibration", type=Path, required=action == "replay")
        parser.set_defaults(func=_run, action=action)


def _run(args):
    try:
        manifest = load_manifest(args.path)
        report = describe(manifest)
        report["action"] = args.action
        if args.action == "inspect":
            if not math.isfinite(args.timeout) or args.timeout <= 0:
                raise AdapterError("--timeout must be positive and finite")
            if not 0 <= args.samples <= 10000:
                raise AdapterError("--samples must be between 0 and 10000")
            if args.samples and not (args.device_id or "").strip():
                raise AdapterError("--device-id required to label recorded samples")
            if args.calibration and not args.samples:
                raise AdapterError("--calibration requires --samples")
            report["device_id"] = args.device_id
            read_ros(report, timeout=args.timeout, samples=args.samples)
        if args.action == "replay" or (args.action == "inspect" and args.calibration):
            _map(args, manifest, report)
        if args.json:
            print(json.dumps(report, ensure_ascii=False, allow_nan=False))
        else:
            _print(report)
        return 2 if report["differences"] else 0
    except OmoError:
        raise
    except (OSError, ValueError, OverflowError, TypeError, ImportError, RuntimeError) as exc:
        raise AdapterError(f"{args.action}: {exc}") from exc


def _recording(items):
    record = dict(items)
    if len(record) != len(items):
        raise AdapterError("duplicate field in JSON recording")
    return record


def _map(args, manifest, report):
    recording = (
        json.loads(args.recording.read_text(encoding="utf-8"), object_pairs_hook=_recording)
        if args.action == "replay" else report
    )
    calibration = read_yaml(args.calibration)
    try:
        states = map_recording(manifest, calibration, args.device_id, recording)
        report["states"] = [asdict(state) for state in states]
        report["calibration_version"] = calibration["version"]
        if len(states) > 1:
            report["paired_hz"] = (len(states) - 1) / (states[-1].stamp - states[0].stamp)
        if args.action == "replay" and args.project:
            from .proposals import compute_proposals

            report["proposals"] = compute_proposals(manifest, states, args.project)
        if args.action == "replay" and args.reference:
            from .proposals import compare

            if not math.isfinite(args.atol) or args.atol < 0:
                raise AdapterError("--atol must be nonnegative and finite")
            reference = json.loads(args.reference.read_text(encoding="utf-8"),
                                   object_pairs_hook=_recording)
            if not isinstance(reference, dict) or "states" not in reference:
                raise AdapterError("expected a reference replay report")
            if ("proposals" in report) != ("proposals" in reference):
                raise AdapterError("reference and current replay must include the same stages")
            compare(reference["states"], report["states"], args.atol, "states")
            if "proposals" in report:
                compare(reference["proposals"], report["proposals"], args.atol, "proposals")
            report["reference_matched"] = True
    except OmoError as error:
        report["differences"].append(str(error))


def _print(report):
    print(report["output_blocked"])
    for ep in report["endpoints"]:
        print(f"{ep['role']} {ep['direction']} {ep['name']} {ep['type']} @ {ep['node']} "
              f"qos={ep['qos']}")
        for peer in ep.get("observed", ()):
            print(f"  observed {peer}")
    for key in ("samples", "states", "proposals"):
        if key in report:
            print(f"{key}: {len(report[key])}")
    if "quality" in report:
        print("raw quality: " + json.dumps(report["quality"], allow_nan=False))
    if "paired_hz" in report:
        print(f"paired samples: {report['paired_hz']:.1f} Hz")
    for key in ("states", "proposals"):
        if report.get(key):
            print(f"last {key}: {json.dumps(report[key][-1], allow_nan=False)}")
    for issue in report["differences"]:
        print(f"difference: {issue}")
