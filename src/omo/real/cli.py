"""List, read and replay real device data. This module has no output or ownership API."""

from __future__ import annotations

import json
import math
from dataclasses import asdict

from .._errors import AdapterError, OmoError
from ..adapter.manifest import MANIFEST_PATH, load_manifest
from .graph import describe
from .reader import read_ros
from .samples import map_recording


def run(args):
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
            if args.raw and not args.samples:
                raise AdapterError("--raw requires --samples")
            report["device_id"] = args.device_id
            read_ros(report, timeout=args.timeout, samples=args.samples)
            if args.samples and not args.raw and manifest.calibration is not None:
                _map(args, manifest, report)
        elif args.action == "replay":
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


def _project_root(profile, project):
    """Only execute code from the project that supplied the profile."""
    root = profile.absolute().parent.parent.resolve()
    if profile.resolve() != root / MANIFEST_PATH:
        raise AdapterError("Sim2Real profile must belong to the project")
    if project is not None and project.resolve() != root:
        raise AdapterError("--project must be the same BotLab project as the Sim2Real profile")
    return root


def _map(args, manifest, report):
    recording = (
        json.loads(args.recording.read_text(encoding="utf-8"), object_pairs_hook=_recording)
        if args.action == "replay" else report
    )
    try:
        states = map_recording(manifest, args.device_id, recording)
        report["states"] = [asdict(state) for state in states]
        report["calibration_version"] = manifest.calibration["version"]
        if len(states) > 1:
            report["paired_hz"] = (len(states) - 1) / (states[-1].stamp - states[0].stamp)
        if args.action == "replay" and (args.compute or args.project):
            from .proposals import compute_proposals

            root = _project_root(manifest.path, args.project)
            report["proposals"] = compute_proposals(manifest, states, root, recording=recording)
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
    if report.get("command_fields"):
        print("command fields=" + ", ".join(report["command_fields"]))
    if report.get("effort_mode"):
        print(f"effort_mode={report['effort_mode']}")
    for ep in report["endpoints"]:
        print(f"{ep['role']} {ep['direction']} {ep['name']} {ep['type']} @ {ep['node']} "
              f"qos={ep['qos']}")
        for binding in ep.get("bindings", {}).values():
            if "encoder" in binding:
                print(f"  encoder={binding['encoder']}")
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
