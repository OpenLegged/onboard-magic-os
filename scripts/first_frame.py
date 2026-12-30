"""Compare completed policy runs without loading a model or contacting a device."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path


def sample(row):
    def ms(name):
        value = float(row[name])
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"invalid {name}")
        return value

    compute, inference = ms("compute_ms"), ms("inference_ms")
    if inference > compute:
        raise ValueError("inference exceeds policy time")
    result = {"feedback_to_publish_ms": ms("age_ms") + ms("first_output_ms"),
              "compute_ms": compute, "inference_ms": inference,
              "non_inference_ms": compute - inference}
    if "measurement_setup_ms" in row:
        setup = ms("measurement_setup_ms")
        # Three independently rounded CSV columns can differ by one 0.0001 ms tick.
        remainder = compute - inference - setup
        if remainder < -0.00015:
            raise ValueError("measurement setup and inference exceed policy time")
        result.update(measurement_setup_ms=setup, remaining_policy_ms=max(0., remainder))
    return result


def summarize(samples):
    if not samples:
        return None
    result = {}
    for key in samples[0]:
        values = sorted(s[key] for s in samples)
        result[key] = {f"p{p}": round(values[math.ceil(len(values) * p / 100) - 1], 4)
                       for p in (50, 95, 99)}
    return result


def compare(paths, period_ms):
    if not math.isfinite(period_ms) or period_ms <= 0 or not paths:
        raise ValueError("provide timing files and a positive period")
    first, subsequent = [], []
    unsent = 0
    for path in paths:
        with path.open(encoding="utf-8", newline="") as stream:
            rows = csv.DictReader(stream)
            for step, row in enumerate(rows, 1):
                try:
                    if int(row["step"]) != step:
                        raise ValueError("missing steps or overwritten first frame")
                    if row["state"] != "sent":
                        if step == 1:
                            raise ValueError("first frame was not sent")
                        unsent += 1
                        continue
                    values = sample(row)
                    if first and first[0].keys() != values.keys():
                        raise ValueError("compare different timing schemas separately")
                    (first if step == 1 else subsequent).append(values)
                except (KeyError, TypeError, ValueError) as exc:
                    raise ValueError(f"{path} line {rows.line_num}: {exc}") from exc
            if rows.line_num < 2:
                raise ValueError(f"{path}: no policy steps")
    missed = sum(s["feedback_to_publish_ms"] > period_ms for s in first)
    return {"runs": len(first), "period_ms": period_ms, "first_over_period": missed,
            "first_over_period_ratio": missed / len(first), "first": summarize(first),
            "later_sent": len(subsequent), "later_unsent": unsent, "later": summarize(subsequent)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--period-ms", type=float, required=True)
    parser.add_argument("files", type=Path, nargs="+")
    args = parser.parse_args()
    try:
        print(json.dumps(compare(args.files, args.period_ms), indent=2, allow_nan=False))
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
