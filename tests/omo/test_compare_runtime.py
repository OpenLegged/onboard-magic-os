import json
from copy import deepcopy

import pytest

from scripts import compare_runtime as compare


def trace():
    return {
        "format": compare.FORMAT, "version": 1,
        "run": {"control_hz": 50, "parameters": {"gain": 1}},
        "controllers": ["left", "right"], "declaration": {"nodes": {"pd": "proc-pd"}},
        "steps": [
            {"index": i, "dt": .02, "time": i * .02, "reset": i == 1,
             "inputs": {"qpos": [0.1], "keys": ["KeyW"]},
             "nodes": {"pd": {"type": "proc-pd", "state": [i], "outputs": [.2]}},
             "output": {"left": [.1], "right": [.2]}, "events": ["reset"] if i else [],
             "metrics": {"compute_ms": 1., "calls": 1}}
            for i in range(2)
        ],
    }


@pytest.mark.parametrize("field,value,category", [
    ("reset", False, compare.NO_INPUT),
    ("inputs", {"qpos": [.10000001], "keys": ["KeyW"]}, compare.NO_INPUT),
    ("output", {"left": [.1], "right": [.3]}, compare.REGRESSION),
    ("nodes", {}, compare.RUNTIME_MISSING),
    ("metrics", {"compute_ms": -1, "calls": 1}, compare.REGRESSION),
    ("events", [], compare.REGRESSION),
])
def test_first_deviation_after_reset(field, value, category):
    web = trace()
    native = deepcopy(web)
    native["steps"][0]["metrics"]["compute_ms"] = 7
    native["steps"][0]["output"]["left"][0] += 1e-7
    native["steps"][1][field] = value
    result = compare.compare_trace(web, native, 1e-6)
    assert result["category"] == category
    assert result["step"] == 1 and result["field"].startswith(field)


def test_declaration_protocol_and_state():
    source = trace()
    assert compare.compare_trace(source, trace(), 1e-6) is None
    native = trace()
    native["steps"][0]["nodes"]["pd"]["state"][0] = 4
    found = compare.compare_trace(source, native, 1e-6)
    assert found == dict(step=0, category=compare.REGRESSION, field="nodes.pd.state[0]", expected=0, actual=4)
    native["controllers"].pop()
    assert compare.compare_trace(source, native, 1e-6)["category"] == compare.DECLARATION
    native["version"] = 2
    assert compare.compare_trace(source, native, 1e-6)["category"] == compare.PROTOCOL


def test_only_explicit_private_reports_include_project_data(tmp_path, capsys):
    web, native = tmp_path / "web", tmp_path / "native"
    web.write_text(json.dumps(trace()))
    changed = trace()
    changed["steps"][1]["events"] = ["local detail"]
    native.write_text(json.dumps(changed))
    args = ["trace", "--web", str(web), "--native", str(native)]
    assert compare.main(args) == 1
    assert json.loads(capsys.readouterr().out)["first"] == {"category": "regression", "step": 1}
    assert compare.main([*args, "--private"]) == 1
    assert json.loads(capsys.readouterr().out)["first"]["actual"] == "local detail"


def test_report_replays_frozen_browser_samples(capsys):
    assert compare.main(["processors"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["cases"] == 65 and report["steps"] == 187 and report["not_executed"]
