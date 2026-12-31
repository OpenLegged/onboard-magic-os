"""Offline cold-versus-warm policy comparison (#32), without a device or ROS.

One isolated worker process over the same replayed virtual joint positions,
twice: with the opt-in policy warmup off (cold) and on (warm). ``drive`` is
the record of one run; ``compare`` turns two records into a report; the command
line reads the records that ``tests/omo/test_benchmark_warmup.py`` saved, so a
report can be made again from a board's files without loading anything.
"""
from __future__ import annotations

import argparse
import io
import json
import math
import os
from contextlib import contextmanager, redirect_stderr
from dataclasses import replace
from pathlib import Path

from scripts.first_frame import summarize

SETTING = "OMO_POLICY_WARMUP"
#: One control period at 50 Hz: a step slower than this misses its slot.
PERIOD_MS = 20.
#: Each consecutive q_des stays inside the preset's 10 rad/s slew limit.
POSITIONS = (.05, -.05, .03, -.07, .04, .06)
#: The same replayed positions again and again: enough later steps for quantiles.
REPEATS = 5
#: The parts of one timed step, in order: the sender's wait for the worker to
#: start, the policy's compute (its measurement setup and inference, and the
#: thread time it took) and the reply's way back to the sender.
SEGMENTS = ("to_worker_ms", "compute_ms", "measurement_setup_ms", "inference_ms", "cpu_ms",
            "from_worker_ms", "reply_ms")
#: Reproducible inference: the CPU provider on one thread, as the warmup tests pin it.
ENV = {"OMO_ORT_PROVIDER": "CPUExecutionProvider", "OMO_ORT_THREADS": "1"}
LINES = {"omo-warmup: ": "warmup", "omo-inference: ": "inference"}


@contextmanager
def _environ(values):
    """What a worker yet to start inherits; the shell is left as it was."""
    saved = {key: os.environ.get(key) for key in values}
    os.environ.update(values)
    try:
        yield
    finally:
        for key, value in saved.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


def _ms(seconds):
    return round(seconds * 1000, 4)


def drive(project, guard, *, enabled, state, positions=None, env=None):
    """The record of one isolated policy over replayed positions, with or without the warmup.

    Nothing here reaches a device or ROS: ``open_policy`` starts the real worker,
    and every step replays ``state`` with one joint position changed. The policy
    preparation is the handshake up to ``ready``, the warmup included.
    """
    from omo import _clock as time
    from omo.contract import JointSample
    from omo.real.control_log import ControlLog
    from omo.real.worker import open_policy

    positions = POSITIONS * REPEATS if positions is None else tuple(positions)
    hz = guard.manifest.document["io"]["rates"]["control_hz"]
    period = 1 / hz
    lines, notes = io.StringIO(), []
    began = guard.clock()
    settings = {SETTING: "1" if enabled else "0", **ENV, **(env or {})}
    with _environ(settings), redirect_stderr(lines), open_policy(project, lambda: True, guard) as link:
        record = {"side": "warm" if enabled else "cold", "ready_ms": _ms(guard.clock() - began),
                  "period_ms": period * 1000, "warmup": None, "inference": None, "notes": notes,
                  "steps": []}
        for line in lines.getvalue().splitlines():
            for prefix, key in LINES.items():
                if line.startswith(prefix):
                    record[key] = json.loads(line[len(prefix):])
            if line.startswith("omo-") and not line.startswith(tuple(LINES)):
                notes.append(line)
        link.log = ControlLog()  # the sender's own per-step timings, as on a board
        targets = []
        for step, position in enumerate(positions, 1):
            time.sleep(max(0., link.due - guard.clock()))
            stamp = state.stamp + link.sequence * period
            joints = (JointSample("joint0", position, 0., 0.), JointSample("joint1", 0., 0., 0.))
            link.request(guard, (replace(state, stamp=stamp, joints=joints), None, (stamp, stamp), .001),
                         guard.clock())
            deadline, frame = guard.clock() + 2, None
            while frame is None:
                frame = link.poll(guard)
                if link.end:
                    raise RuntimeError(f"step {step}: the policy ended: {link.end}")
                if frame is None and guard.clock() >= deadline:
                    raise RuntimeError(f"step {step}: missing policy frame")
                time.sleep(.001)
            targets.append([target.q_des for _, target in frame.targets])
        rows = list(link.log.rows)
    if len(rows) != len(targets):
        raise RuntimeError("the timing log and the frames disagree")
    for index, row in enumerate(rows):  # rounded as the timing CSV is
        values = {key: round(value, 4) for key in ("age_ms", "late_ms", *SEGMENTS)
                  if (value := getattr(row, key)) is not None}
        record["steps"].append({"step": row.step, "calls": row.calls, "targets": targets[index], **values})
    return record


def _valid(record):
    steps = record.get("steps")
    if not steps or [step["step"] for step in steps] != list(range(1, len(steps) + 1)):
        raise ValueError(f"{record.get('side')}: missing steps")
    for key in ("ready_ms", "period_ms"):
        value = record.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError(f"{record.get('side')}: invalid {key}")
    for step in steps:
        for key in ("age_ms", *SEGMENTS):
            value = step.get(key)
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f"{record.get('side')} step {step['step']}: invalid {key}")
        if not step["targets"] or any(type(v) not in (int, float) or not math.isfinite(v) for v in step["targets"]):
            raise ValueError("expected finite target values")
        if len(step["targets"]) != len(steps[0]["targets"]):
            raise ValueError(f"{record.get('side')} step {step['step']}: target count changed")


def _over(steps, period_ms, key):
    """The share of steps whose ``key`` exceeded one control period."""
    return sum(step[key] > period_ms for step in steps) / len(steps)


def _spread(cold, warm):
    """``(identical, largest absolute difference)`` over every target of every step."""
    pairs = [(a, b) for first, second in zip(cold["steps"], warm["steps"])
             for a, b in zip(first["targets"], second["targets"])]
    diff = max((abs(a - b) for a, b in pairs), default=0.)
    return all(a == b for a, b in pairs), diff


def compare(cold, warm, *, period_ms=None):
    """Cold against warm over the same replayed positions: what the warmup cost,
    what it saved on the first frame, how many steps missed a period, what the
    later steps cost, and whether the targets are the same either way."""
    for record in (cold, warm):
        _valid(record)
    if {cold.get("side"), warm.get("side")} != {"cold", "warm"}:
        raise ValueError("compare a cold record with a warm record")
    if cold["side"] != "cold":
        cold, warm = warm, cold
    if len(cold["steps"]) != len(warm["steps"]):
        raise ValueError("compare runs of the same length")
    if (cold["period_ms"] != warm["period_ms"] or cold["period_ms"] <= 0
            or len(cold["steps"][0]["targets"]) != len(warm["steps"][0]["targets"])):
        raise ValueError("compare runs with matching periods and target widths")
    if period_ms is None:
        period_ms = cold["period_ms"]
    if not math.isfinite(period_ms) or period_ms <= 0:
        raise ValueError("provide a positive period")
    sides = {"cold": cold, "warm": warm}
    first = {side: {key: record["steps"][0][key] for key in ("age_ms", *SEGMENTS)}
             for side, record in sides.items()}
    match, diff = _spread(cold, warm)
    return {
        "period_ms": period_ms, "steps": len(cold["steps"]),
        "preparation_ms": {"cold": cold["ready_ms"], "warm": warm["ready_ms"],
                           "warmup_added_ms": round(warm["ready_ms"] - cold["ready_ms"], 4)},
        "warmup": warm["warmup"], "inference": {side: record["inference"] for side, record in sides.items()},
        "first_frame_ms": first,
        "first_feedback_to_reply_ms": {side: round(f["age_ms"] + f["reply_ms"], 4) for side, f in first.items()},
        "over_period": {
            key: {side: _over(record["steps"], period_ms, key) for side, record in sides.items()}
            for key in ("compute_ms", "reply_ms")},
        "first_frame_over_period": {key: {side: f[key] > period_ms for side, f in first.items()}
                                    for key in ("compute_ms", "reply_ms")},
        "later": {side: summarize([{key: step[key] for key in SEGMENTS} for step in record["steps"][1:]])
                  for side, record in sides.items()},
        "targets": {"match": match, "max_abs_diff": diff},
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cold", type=Path, required=True, help="record without the warmup")
    parser.add_argument("--warm", type=Path, required=True, help="record with OMO_POLICY_WARMUP=1")
    parser.add_argument("--period-ms", type=float, help="default: the records' control period")
    args = parser.parse_args()
    try:
        report = compare(json.loads(args.cold.read_text(encoding="utf-8")),
                         json.loads(args.warm.read_text(encoding="utf-8")), period_ms=args.period_ms)
        print(json.dumps(report, indent=2, allow_nan=False))
    except (ValueError, KeyError, TypeError, AttributeError, OSError) as exc:
        parser.error(f"Cannot compare warmup records ({exc})")
