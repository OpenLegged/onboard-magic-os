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


def indexed(*pairs):
    """Trace whose steps carry the given (index, reset) pairs in order."""
    web = trace()
    web["steps"] = [dict(deepcopy(web["steps"][0]), index=index, reset=reset) for index, reset in pairs]
    return web


def with_output(side, absent=(), undeclared=()):
    """Equal traces except that the steps after reset on the given side drop or add controller outputs."""
    web, native = trace(), trace()
    for data in {"both": (web, native), "web": (web,), "native": (native,)}[side]:
        for sample in data["steps"][1:]:
            for name in absent:
                del sample["output"][name]
            for name in undeclared:
                sample["output"][name] = [0]
    return web, native


def duplicated():
    web, native = trace(), trace()
    web["controllers"] = native["controllers"] = ["left", "left"]
    return web, native


@pytest.mark.parametrize("pairs,step,expected,actual", [
    pytest.param([(0, False), (0, False)], 1, "> 0", 0, id="duplicate"),
    pytest.param([(3, False), (2, True)], 1, "> 3", 2, id="reset-backwards-nonzero"),
    pytest.param([(1, False), (0, False)], 1, "> 1", 0, id="backwards"),
    pytest.param([(0, False), (2, False), (1, False)], 2, "> 2", 1, id="out-of-order"),
    pytest.param([(-1, False), (0, False)], 0, ">= 0", -1, id="negative"),
    pytest.param([(0, False), (0, True), (0, False)], 2, "> 0", 0, id="duplicate-after-reset"),
])
def test_index_must_be_non_negative_and_strictly_increasing(pairs, step, expected, actual):
    web = indexed(*pairs)
    found = compare.compare_trace(web, deepcopy(web), 1e-6)
    assert found == dict(step=step, category=compare.PROTOCOL, field="index", trace="web", expected=expected, actual=actual)


def test_index_order_is_reported_for_the_native_trace_alone():
    web, native = indexed((0, False), (1, False)), indexed((0, False), (0, False))
    found = compare.compare_trace(web, native, 1e-6)
    assert found == dict(step=1, category=compare.PROTOCOL, field="index", trace="native", expected="> 0", actual=0)


@pytest.mark.parametrize("pairs", [
    pytest.param([(0, False), (1, False), (2, False)], id="plain"),
    pytest.param([(0, False), (0, True), (1, False)], id="reset-restarts-from-zero"),
    pytest.param([(0, False), (1, True), (2, False)], id="reset-continues"),
    pytest.param([(0, True), (1, False)], id="reset-on-first-step"),
    pytest.param([(0, False), (0, True), (0, True), (1, False)], id="consecutive-resets"),
])
def test_index_may_restart_from_zero_on_reset(pairs):
    web = indexed(*pairs)
    assert compare.compare_trace(web, deepcopy(web), 1e-6) is None


@pytest.mark.parametrize("side,category,trace", [
    pytest.param("both", compare.NO_INPUT, "web", id="both"),
    pytest.param("web", compare.NO_INPUT, "web", id="web"),
    pytest.param("native", compare.REGRESSION, "native", id="native"),
])
@pytest.mark.parametrize("absent,undeclared", [
    pytest.param(["right"], [], id="absent"),
    pytest.param([], ["arm"], id="undeclared"),
])
def test_output_keys_must_match_controllers_on_each_trace(side, category, trace, absent, undeclared):
    web, native = with_output(side, absent, undeclared)
    found = compare.compare_trace(web, native, 1e-6)
    assert found == dict(step=1, category=category, field="output", trace=trace, absent=absent, undeclared=undeclared)


@pytest.mark.parametrize("value", [None, [], "left"])
def test_output_must_be_a_mapping(value):
    web, native = trace(), trace()
    web["steps"][1]["output"] = native["steps"][1]["output"] = value
    found = compare.compare_trace(web, native, 1e-6)
    assert found == dict(step=1, category=compare.PROTOCOL, field="output", trace="web")


@pytest.mark.parametrize("controllers", [["left", "left"], ["left", "right", "left"]])
def test_controllers_must_be_unique(controllers):
    web, native = trace(), trace()
    web["controllers"], native["controllers"] = list(controllers), list(controllers)
    found = compare.compare_trace(web, native, 1e-6)
    assert found == dict(category=compare.NO_INPUT, field="controllers", reason="duplicate")


def test_single_controller_output_matches_declaration():
    web = trace()
    web["controllers"] = ["left"]
    for sample in web["steps"]:
        del sample["output"]["right"]
    assert compare.compare_trace(web, deepcopy(web), 1e-6) is None


@pytest.mark.parametrize("traces,public", [
    pytest.param(lambda: with_output("both", absent=["right"]), {"category": "missing_test_input", "step": 1}, id="output"),
    pytest.param(lambda: (indexed((0, False), (1, False)), indexed((0, False), (0, False))),
                 {"category": "protocol_incompatible", "step": 1}, id="index"),
    pytest.param(duplicated, {"category": "missing_test_input"}, id="controllers"),
])
def test_structural_reports_stay_private_by_default(tmp_path, capsys, traces, public):
    paths = [tmp_path / name for name in ("web", "native")]
    for path, data in zip(paths, traces()):
        path.write_text(json.dumps(data))
    args = ["trace", "--web", str(paths[0]), "--native", str(paths[1])]
    assert compare.main(args) == 1
    assert json.loads(capsys.readouterr().out)["first"] == public
    assert compare.main([*args, "--private"]) == 1
    private = json.loads(capsys.readouterr().out)["first"]
    assert {key: private[key] for key in public} == public and len(private) > len(public)

@pytest.mark.parametrize("name", ["", "  ", None, [], {}])
def test_controller_ids_are_nonempty_strings(name):
    web = trace()
    web["controllers"] = [name]
    assert compare.compare_trace(web, deepcopy(web), 1e-6) == dict(category=compare.PROTOCOL, field="controllers")


def test_missing_entire_native_output_is_a_regression():
    native = trace()
    del native["steps"][1]["output"]
    assert compare.compare_trace(trace(), native, 1e-6) == dict(
        category=compare.REGRESSION, step=1, field="output", trace="native")


def test_review_only_proposes_replayed_cases(tmp_path, monkeypatch):
    from scripts import processor_replay as replay

    golden = {"version": 1, "cases": [replay.CASES[0]], "pendingTypes": []}
    fixture, incoming, patch = (tmp_path / name for name in ("original", "incoming", "proposal"))
    monkeypatch.setattr(replay, "GOLDEN", golden)
    monkeypatch.setattr(replay, "FIXTURE", fixture)
    fixture.write_text(json.dumps(golden) + "\n")
    incoming.write_text(json.dumps(golden, indent=2))
    assert compare.review(incoming, patch)["changed"]
    assert patch.read_text().startswith("--- a/tests/fixtures/processors.json")
    with pytest.raises(FileExistsError):
        compare.review(incoming, patch)
    bad = deepcopy(golden)
    bad["cases"][0]["steps"][0]["outputs"][0][0] += 1
    incoming.write_text(json.dumps(bad))
    blocked = tmp_path / "blocked"
    assert compare.review(incoming, blocked)["first"]["category"] == compare.REGRESSION
    assert not blocked.exists()
    assert fixture.read_text() == json.dumps(golden) + "\n"
