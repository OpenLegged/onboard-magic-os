"""Summarize comparable board runs without disclosing devices, projects or command lines."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from scripts.first_frame import summarize


def read(path):
    with path.open(encoding="utf-8") as src:
        reports = [json.loads(line.split(": ", 1)[1]) for line in src if line.startswith("omo-startup: ")]
    if len(reports) != 1:
        raise ValueError("expected exactly one startup record per run")
    record = reports[0]
    if "failed_phase" in record:
        raise ValueError("failed start cannot be included in a successful-start comparison")
    phases = record["phases_ms"]
    result = {name + "_ms": phases[name] for name in ("host", "policy", "ros", "prepare")}
    for key in ("to_first_request_ms", "first_request_to_publish_ms", "to_first_publish_ms"):
        result[key] = record[key]
    if "policy_ros_overlap_ms" in record:
        result["policy_ros_overlap_ms"] = record["policy_ros_overlap_ms"]
    if any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in result.values()):
        raise ValueError("expected finite nonnegative durations")
    if result.get("policy_ros_overlap_ms", 0) > min(result["policy_ms"], result["ros_ms"]):
        raise ValueError("invalid policy and ROS overlap")
    return result


def group(paths):
    samples = [read(path) for path in paths]
    if not samples or any(row.keys() != samples[0].keys() for row in samples):
        raise ValueError("each group needs a consistent timing schema")
    return {"runs": len(samples), "timings": summarize(samples)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for side in ("before", "after"):
        parser.add_argument("--" + side, nargs="+", required=True, type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps({"before": group(args.before), "after": group(args.after)}, indent=2))
    except (OSError, KeyError, ValueError, TypeError, OverflowError) as exc:
        parser.error(f"Cannot compare policy startup records ({type(exc).__name__})")
