"""Offline cold-versus-warm benchmark for #32: ``scripts/benchmark_warmup.py`` over the real worker.

On a board, with the real worker and no device or ROS::

    OMO_WARMUP_REPORT=tmp/warmup pytest -s tests/omo/test_benchmark_warmup.py

saves ``cold.json``, ``warm.json`` and ``report.json`` there, and
``python -m scripts.benchmark_warmup --cold tmp/warmup/cold.json --warm tmp/warmup/warm.json``
prints the report again from those files alone.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np
import pytest

from omo import _clock as time
from omo import authority
from omo.real import warmup
from scripts import benchmark_warmup as bench
from tests.omo.conftest import hide_ros
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_step_wire import STATE

onnx = pytest.importorskip("onnx")


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    """No ROS, no device command, and no warmup or provider setting inherited from the shell."""
    for key in (warmup.SETTING, "OMO_ORT_PROVIDER", "OMO_ORT_THREADS"):
        monkeypatch.delenv(key, raising=False)
    hide_ros(monkeypatch)
    monkeypatch.setattr(authority, "run_command",
                        lambda *args: pytest.fail("a benchmark never runs a device command"))


@pytest.fixture
def recurrent(project):
    """The policy becomes a recurrent float32 model: every target sums the positions so far."""
    def tensor(name):
        return onnx.helper.make_tensor_value_info(name, onnx.TensorProto.FLOAT, [1, 1])
    graph = onnx.helper.make_graph(
        [onnx.helper.make_node("Add", ["obs", "state_in"], ["action"]),
         onnx.helper.make_node("Add", ["state_in", "obs"], ["state"])],
        "accum", [tensor("obs"), tensor("state_in")], [tensor("action"), tensor("state")])
    model = onnx.helper.make_model(graph, opset_imports=[onnx.helper.make_opsetid("", 13)])
    model.ir_version = 9
    onnx.checker.check_model(model)
    onnx.save(model, str(project / "accum.onnx"))
    controller = project / "controller.py"
    source = controller.read_text().replace("import Robot", "import Model, concat, Robot")
    controller.write_text(source.replace(
        "constant([0.9, -1.4])",
        'concat([Model("accum.onnx")(robot.joint_position().at(0)), constant([0])])'))
    return project


@pytest.fixture
def guard(rig):
    guard = arm(rig)  # inspected on the bench's own clock
    guard.clock = time.monotonic  # from here the worker's timings are real
    return guard


def _history(positions):
    """What ``accum.onnx`` answers over ``positions`` from a zero state: a float32 running sum."""
    state, expected = np.float32(0), []
    for position in positions:
        position = np.float32(position)
        expected.append(float(position + state))
        state = position + state
    return expected


def _record(side, compute, *, targets=None, warmup=None):
    """A record as ``drive`` writes one, from a list of compute times."""
    steps = []
    for step, ms in enumerate(compute, 1):
        value = .5 if targets is None else targets[step - 1]
        steps.append({"step": step, "calls": 1, "targets": [value], "age_ms": 1., "late_ms": 0.,
                      "to_worker_ms": .5, "compute_ms": ms, "measurement_setup_ms": 0.,
                      "inference_ms": ms / 2, "cpu_ms": ms / 2, "from_worker_ms": .2, "reply_ms": ms + 1.})
    return {"side": side, "ready_ms": 100., "period_ms": 20., "warmup": warmup,
            "inference": {}, "notes": [], "steps": steps}


# -- the arithmetic, over records from a file ------------------------------------


def test_report_separates_the_first_frame_the_period_and_the_later_steps():
    report = bench.compare(_record("cold", [35., 5., 5., 5.]),
                           _record("warm", [6., 5., 5., 5.], warmup={"status": "warmed", "total_ms": 12.}))
    assert report["first_frame_ms"]["cold"]["compute_ms"] == 35 and report["first_frame_ms"]["warm"]["compute_ms"] == 6
    assert report["first_feedback_to_reply_ms"] == {"cold": 37., "warm": 8.}
    assert report["over_period"] == {"compute_ms": {"cold": .25, "warm": 0.}, "reply_ms": {"cold": .25, "warm": 0.}}
    assert report["first_frame_over_period"]["compute_ms"] == {"cold": True, "warm": False}
    assert report["later"]["cold"]["compute_ms"] == {"p50": 5., "p95": 5., "p99": 5.}
    assert set(report["later"]["warm"]) == set(bench.SEGMENTS)
    assert report["preparation_ms"] == {"cold": 100., "warm": 100., "warmup_added_ms": 0.}
    assert report["warmup"]["total_ms"] == 12 and report["period_ms"] == 20 and report["steps"] == 4


def test_targets_are_compared_exactly_and_their_largest_difference_reported():
    same = bench.compare(_record("cold", [1., 1.], targets=[.5, .25]),
                         _record("warm", [1., 1.], targets=[.5, .25]))
    assert same["targets"] == {"match": True, "max_abs_diff": 0.}
    other = bench.compare(_record("cold", [1.], targets=[.5]), _record("warm", [1.], targets=[.25]))
    assert other["targets"] == {"match": False, "max_abs_diff": .25}


def test_records_are_read_in_either_order_and_their_own_period_is_the_default():
    cold, warm = _record("cold", [1.]), _record("warm", [2.])
    cold["period_ms"] = warm["period_ms"] = 10.
    report = bench.compare(warm, cold, period_ms=1.5)
    assert report["period_ms"] == 1.5 and report["over_period"]["compute_ms"] == {"cold": 0., "warm": 1.}
    report = bench.compare(warm, cold)
    assert report["period_ms"] == 10 and report["over_period"]["compute_ms"] == {"cold": 0., "warm": 0.}
    assert report["first_frame_ms"]["cold"]["compute_ms"] == 1.


@pytest.mark.parametrize("problem", ["same side", "length", "negative", "missing", "nan", "period"])
def test_incomplete_or_incomparable_records_are_refused(problem):
    cold, warm = _record("cold", [1., 1.]), _record("warm", [1., 1.])
    period_ms = None
    if problem == "same side":
        warm["side"] = "cold"
    elif problem == "length":
        warm["steps"].pop()
    elif problem == "negative":
        warm["steps"][0]["inference_ms"] = -.1
    elif problem == "missing":
        del cold["steps"][0]["to_worker_ms"]
    elif problem == "nan":
        cold["steps"][1]["reply_ms"] = float("nan")
    else:
        period_ms = 0
    with pytest.raises(ValueError):
        bench.compare(cold, warm, period_ms=period_ms)


# -- the real worker over replayed positions -------------------------------------


def test_real_worker_cold_and_warm_over_replayed_positions(recurrent, guard, tmp_path):
    positions = bench.POSITIONS * bench.REPEATS
    cold = bench.drive(recurrent, guard, enabled=False, state=STATE)
    warm = bench.drive(recurrent, guard, enabled=True, state=STATE)
    report = bench.compare(cold, warm)

    # Preparation: off by default, and on, the warmup ran its runs on the CPU provider before ready.
    assert cold["warmup"] is None and cold["notes"] == []
    assert report["warmup"]["status"] == "warmed" and report["warmup"]["runs"] == warmup.RUNS
    (entry,) = report["warmup"]["sessions"].values()
    assert entry["status"] == "warmed" and len(entry["run_ms"]) == warmup.RUNS
    assert warm["ready_ms"] >= report["warmup"]["total_ms"] > 0
    assert all(info == {"providers": [warmup.CPU], "intra_op_threads": 1}
               for run in report["inference"].values() for info in run.values())
    # Every step's segments are on the record; the setup cost is the first frame's alone.
    for record in (cold, warm):
        assert [step["step"] for step in record["steps"]] == list(range(1, len(positions) + 1))
        assert all(step["calls"] == 1 for step in record["steps"])
        assert record["steps"][0]["measurement_setup_ms"] > 0
        assert all(step["measurement_setup_ms"] == 0 for step in record["steps"][1:])
        assert all(step["compute_ms"] >= step["inference_ms"] for step in record["steps"])
    for side in ("cold", "warm"):
        first, later = report["first_frame_ms"][side], report["later"][side]
        assert set(first) == {*bench.SEGMENTS, "age_ms"} and all(value > 0 for value in first.values())
        assert set(later) == set(bench.SEGMENTS)
        assert all(later[key]["p50"] <= later[key]["p95"] <= later[key]["p99"] for key in later)
        assert 0 <= report["over_period"]["compute_ms"][side] <= 1
        assert 0 <= report["over_period"]["reply_ms"][side] <= 1
    # Targets: the same recurrent history either way, and as the model says.
    expected = _history(positions)
    for record in (cold, warm):
        assert [step["targets"][0] for step in record["steps"]] == pytest.approx(expected, rel=1e-6)
        assert {step["targets"][1] for step in record["steps"]} == {0.}
    assert report["targets"] == {"match": True, "max_abs_diff": 0.}
    # Saved for the board; the same report again from the two files alone.
    folder = Path(os.environ.get("OMO_WARMUP_REPORT", tmp_path))
    folder.mkdir(parents=True, exist_ok=True)
    for side, record in (("cold", cold), ("warm", warm)):
        (folder / f"{side}.json").write_text(json.dumps(record))
    (folder / "report.json").write_text(json.dumps(report, indent=2))
    again = bench.compare(json.loads((folder / "cold.json").read_text()),
                          json.loads((folder / "warm.json").read_text()))
    assert again == report
    print(json.dumps(report, indent=2))
