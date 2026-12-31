"""Compare frozen browser cases or two runtime traces. See docs/runtime-comparison.md."""
from __future__ import annotations

import argparse
import json
import math
import tempfile
from contextlib import closing
from pathlib import Path

FORMAT = "omo-runtime-trace"
REGRESSION = "regression"
DECLARATION = "sdk_declaration_change"
RUNTIME_MISSING = "runtime_missing"
PROTOCOL = "protocol_incompatible"
NO_INPUT = "missing_test_input"


def difference(expected, actual, path, *, atol, category=REGRESSION):
    """First divergent leaf in recording order. Exact comparisons for input and schema."""
    if isinstance(expected, dict) and isinstance(actual, dict):
        for key in dict.fromkeys([*expected, *actual]):
            if key not in actual or key not in expected:
                reason = RUNTIME_MISSING if path == "nodes" and key not in actual else category
                return dict(category=reason, field=f"{path}.{key}", missing="native" if key not in actual else "web")
            found = difference(expected[key], actual[key], f"{path}.{key}", atol=atol, category=category)
            if found:
                return found
        return None
    if isinstance(expected, list) and isinstance(actual, list):
        if len(expected) != len(actual):
            return dict(category=category, field=path + ".length", expected=len(expected), actual=len(actual))
        for i, value in enumerate(expected):
            found = difference(value, actual[i], f"{path}[{i}]", atol=atol, category=category)
            if found:
                return found
        return None
    numeric = all(type(value) in (int, float) for value in (expected, actual))
    if numeric:
        if all(map(math.isfinite, (expected, actual))) and (
                expected == actual or (atol and math.isclose(expected, actual, rel_tol=0, abs_tol=atol))):
            return None
    elif type(expected) is type(actual) and expected == actual:
        return None
    return dict(category=category, field=path, expected=expected, actual=actual)


def compare_step(web, native, atol):
    for key in ("index", "time", "dt", "inputs", "reset"):
        if key not in web or key not in native:
            return dict(category=NO_INPUT, field=key)
        found = difference(web[key], native[key], key, atol=0, category=NO_INPUT)
        if found:
            return found
    for key in ("nodes", "output", "events", "metrics"):
        if key not in web or key not in native:
            return dict(category=NO_INPUT, field=key)
        left, right = web[key], native[key]
        if key == "metrics":
            # Timing values vary by backend. Require the same keys, units and valid samples.
            for name in left.keys() & right.keys():
                if name.endswith(("_ms", "_us", "_ns")):
                    if not all(type(v) in (float, int) and math.isfinite(v) and v >= 0
                               for v in (left[name], right[name])):
                        return dict(category=REGRESSION, field=f"metrics.{name}", reason="invalid duration")
            left = {k: 0 if k.endswith(("_ms", "_us", "_ns")) else v for k, v in left.items()}
            right = {k: 0 if k.endswith(("_ms", "_us", "_ns")) else v for k, v in right.items()}
        found = difference(left, right, key, atol=atol)
        if found:
            return found
    return None


def step_problem(sample, side, previous, controllers):
    """Defects of one recorded step on its own, so an equal defect on both sides cannot pass.

    A reset step may restart the index from 0; every other step must increase it. The web
    recording is the reference: lacking a declared controller it cannot verify the native run
    (NO_INPUT), while the native run lacking or adding one is a regression.
    """
    index = sample["index"]
    if index < 0:
        return dict(category=PROTOCOL, field="index", trace=side, expected=">= 0", actual=index)
    if previous is not None and index <= previous and not (sample["reset"] and index == 0):
        return dict(category=PROTOCOL, field="index", trace=side, expected=f"> {previous}", actual=index)
    if "output" not in sample:
        return dict(category=NO_INPUT if side == "web" else REGRESSION, field="output", trace=side)
    output = sample["output"]
    if not isinstance(output, dict):
        return dict(category=PROTOCOL, field="output", trace=side)
    absent = [name for name in controllers if name not in output]
    undeclared = [key for key in output if key not in controllers]
    if absent or undeclared:
        return dict(category=NO_INPUT if side == "web" else REGRESSION, field="output", trace=side,
                    absent=absent, undeclared=undeclared)
    return None


def compare_trace(web, native, atol):
    for trace in (web, native):
        if trace.get("format") != FORMAT or type(trace.get("version")) is not int or trace["version"] != 1:
            return dict(category=PROTOCOL, field="format/version")
    for key, category in (("run", NO_INPUT), ("controllers", DECLARATION), ("declaration", DECLARATION)):
        if key not in web or key not in native:
            return dict(category=NO_INPUT, field=key)
        found = difference(web[key], native[key], key, atol=0, category=category)
        if found:
            return found
    if not web.get("steps") or not native.get("steps"):
        return dict(category=NO_INPUT, field="steps")
    for trace in (web, native):
        if not isinstance(trace["controllers"], list) or not trace["controllers"]:
            return dict(category=NO_INPUT, field="controllers")
        if any(not isinstance(name, str) or not name.strip() for name in trace["controllers"]):
            return dict(category=PROTOCOL, field="controllers")
        if len(set(trace["controllers"])) != len(trace["controllers"]):
            return dict(category=NO_INPUT, field="controllers", reason="duplicate")
        if not isinstance(trace["steps"], list):
            return dict(category=PROTOCOL, field="steps")
    controllers, previous = web["controllers"], {"web": None, "native": None}
    for i, step in enumerate(web["steps"]):
        if i >= len(native["steps"]):
            return dict(category=NO_INPUT, field="steps", step=i)
        for side, sample in (("web", step), ("native", native["steps"][i])):
            if not isinstance(sample, dict):
                return dict(category=PROTOCOL, step=i, field="steps")
            if type(sample.get("reset")) is not bool or type(sample.get("index")) is not int:
                return dict(category=PROTOCOL, step=i, field="index/reset")
            for key in ("dt", "time"):
                if type(sample.get(key)) not in (int, float) or not math.isfinite(sample[key]):
                    return dict(category=NO_INPUT, step=i, field=key)
            if sample["dt"] <= 0:
                return dict(category=PROTOCOL, step=i, field="dt")
            found = step_problem(sample, side, previous[side], controllers)
            if found:
                return dict(found, step=i)
            previous[side] = sample["index"]
        found = compare_step(step, native["steps"][i], atol)
        if found:
            return dict(found, step=i)
    if len(native["steps"]) > len(web["steps"]):
        return dict(category=NO_INPUT, field="steps", step=len(web["steps"]))
    return None


def processors(case_index):
    from botlab._contract import SUPPORTED_NODE_TYPES

    from scripts.processor_replay import CASES, GOLDEN, REGISTRY, neutral_inputs, replay

    if GOLDEN["version"] != 1:
        return {"first": {"category": PROTOCOL, "field": "version"}}
    cases = range(len(CASES)) if case_index is None else [case_index]
    report = dict(cases=0, steps=0, not_executed=GOLDEN["pendingTypes"], first=None)
    for index in cases:
        if not 0 <= index < len(CASES):
            raise ValueError("case outside recorded range")
        case = CASES[index]
        node = case["type"]
        where = dict(case=index, node=node, reproduce=f"python -m scripts.compare_runtime processors --case {index}")
        if node not in SUPPORTED_NODE_TYPES or node not in REGISTRY:
            report["first"] = dict(where, category=DECLARATION if node not in SUPPORTED_NODE_TYPES else RUNTIME_MISSING)
            break
        report["cases"] += 1
        with tempfile.TemporaryDirectory() as folder, neutral_inputs(), closing(replay(case, Path(folder))) as frames:
            for step, (recorded, actual) in enumerate(frames):
                report["steps"] += 1
                found = difference(recorded["outputs"], [value.tolist() for value in actual], "outputs", atol=1e-9)
                if found:
                    report["first"] = dict(where, step=step, **found)
                    return report
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    golden = commands.add_parser("processors")
    golden.add_argument("--case", type=int)
    trace = commands.add_parser("trace")
    trace.add_argument("--web", type=Path, required=True)
    trace.add_argument("--native", type=Path, required=True)
    trace.add_argument("--private", action="store_true", help="include field names and values in local output")
    args = parser.parse_args(argv)
    try:
        if args.mode == "processors":
            report = processors(args.case)
        else:
            web, native = (json.loads(p.read_text(encoding="utf-8")) for p in (args.web, args.native))
            found = compare_trace(web, native, 1e-6)
            if found and not args.private:
                found = {k: found[k] for k in ("category", "step") if k in found}
            report = {"first": found}
    except (OSError, ValueError, AttributeError, TypeError, KeyError) as error:
        parser.error(f"cannot read runtime data ({type(error).__name__})")
    print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
    return int(report["first"] is not None)


if __name__ == "__main__":
    raise SystemExit(main())
