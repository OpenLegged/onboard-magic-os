"""Web controller telemetry measures actual inference, independently of project ticks."""

import json
from contextlib import closing, contextmanager
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from omo.botlab_project import CompiledProject
from omo.sim import SimAdapter
from tests.omo.conftest import write_arm_project

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")

EMPTY = {"metrics": {}, "readback": {}, "calls": 0, "inference_ms": 0.0}


@contextmanager
def arm(tmp_path, expression, *, metrics=True):
    folder = write_arm_project(tmp_path / "arm")
    controller = folder / "controller.py"
    prefix = controller.read_text().partition("def create_controller")[0]
    prefix = prefix.replace("constant, project", "constant, project, Model, concat, policy_bank, state_machine")
    prefix = prefix.replace("physics_hz=200)", 'physics_hz=200, parameters={"gain":{"default":0,"range":[-1,1]}})')
    controller.write_text(prefix + f'''
actor = Model("assets/model.onnx")

def create_controller(sim):
    value = robot.commands("gain", 0, 0).at(0)
    prediction = {expression}
    return PolicyController(robot, control=concat([prediction, constant([0])]).action(),
                            metrics={{"prediction": prediction, "input": value}} if {metrics} else None)
''')
    (folder / "assets").mkdir()
    identity = Path(__file__).parents[1] / "assets/identity.onnx"
    (folder / "assets/model.onnx").write_bytes(identity.read_bytes())
    with closing(CompiledProject(folder)) as project:
        project.prepare()
        project.reset()
        yield project, SimAdapter(project.physics.model, project.physics.data).snapshot()


def test_command_readback_and_metrics_are_current_even_when_onnx_skips(tmp_path):
    with arm(tmp_path, 'actor(value, control_decimation=2, call_id="actor")') as (project, state):
        assert project.telemetry() == EMPTY
        touch = {"type": "touch", "active": True, "pressed": ["accelerator"]}
        project.compute(replace(state, controls=(touch,)), simulation=True)
        first = project.telemetry()
        assert first["metrics"] == {"input": 1, "prediction": 1}
        assert first["readback"] == {"gain": 1}
        assert first["calls"] == 1 and first["inference_ms"] > 0
        project.compute(state, simulation=True)
        second = project.telemetry()
        assert second == {**first, "readback": {"gain": 0}, "metrics": {"input": 0, "prediction": 1}}
        assert first["metrics"]["input"] == 1
        project.compute(state, simulation=True)
        assert project.telemetry()["calls"] == 2
        project.reset(reset_physics=False)
        assert project.telemetry() == EMPTY


@pytest.mark.parametrize("metrics", [False, True])
def test_decisions_follow_the_state_machine_and_simulator_clock_across_reset(tmp_path, metrics):
    expression = '''state_machine(value, initial=2, transitions=[
        {"from": 2, "command": 1, "to": 7},
        {"from": 7, "after_steps": 2, "to": 4},
    ]).state'''
    with arm(tmp_path, expression, metrics=metrics) as (project, state):
        assert project.telemetry() == EMPTY

        def step(stamp, command, code, elapsed):
            result = project.compute(replace(state, stamp=stamp), simulation=True, parameters={"gain": command})
            assert result.control[0] == code
            snapshot = json.loads(json.dumps(project.telemetry(), allow_nan=False))
            assert snapshot["metrics"] == ({"prediction": code, "input": command} if metrics else {})
            assert snapshot["decisions"] == [{
                "nodeId": "state-machine", "stateCode": code, "elapsedSteps": elapsed, "simTime": stamp,
            }]

        # The incoming simulator clock can start well after controller step zero.
        step(12.50, 0, 2, 0)
        step(12.52, 1, 7, 0)
        step(12.54, 1, 7, 1)
        step(12.56, 1, 4, 0)
        project.reset(reset_physics=False)
        assert project.telemetry() == EMPTY
        step(0.0, 0, 2, 0)


def test_policy_gate_and_two_stages_count_only_active_successful_calls(tmp_path, monkeypatch):
    from botlab._runtime._processors import _model

    expression = '''policy_bank(value, inputs={"walk": value}, policies=[
        {"key": "walk", "mode": 1, "pipeline": [{"model": actor}, {"model": actor}]},
    ])'''
    with arm(tmp_path, expression) as (project, state):
        stamps = iter([0, 500_000, 600_000, 1_800_000])
        monkeypatch.setattr(_model, "time", SimpleNamespace(perf_counter_ns=lambda: next(stamps)))
        project.compute(state, simulation=True)
        assert project.telemetry()["calls"] == 0
        project.compute(state, simulation=True, parameters={"gain": 1})
        assert project.telemetry()["calls"] == 2
        assert project.telemetry()["inference_ms"] == pytest.approx(1.2)
        project.compute(state, simulation=True, parameters={"gain": 0})
        assert project.telemetry()["calls"] == 2


def test_failed_run_is_not_counted(tmp_path, monkeypatch):
    def fail(*args):
        raise RuntimeError("test inference failed")

    with arm(tmp_path, 'actor(value, call_id="actor")') as (project, state):
        project.compute(state, simulation=True)
        before = project.telemetry()
        processor = project._run.session._executor.get_processor("actor")
        monkeypatch.setattr(processor._runtime.session, "run", fail)
        with pytest.raises(ValueError, match="test inference failed"):
            project.compute(state, simulation=True)
        assert project.telemetry() == before


def test_only_finite_project_scalars_are_serialized(tmp_path):
    from botlab._runtime import _command_input

    with arm(tmp_path, "value") as (project, state):
        project.compute(state, simulation=True)
        project._metrics.record_metrics(0.0, {"ok": 0.25, "bad": float("nan"), "invalid": True})
        _command_input.report_command_readback("unrelated", {"parameterNames": ["another"]}, [1.0])
        try:
            _command_input.report_command_readback("commands", {"parameterNames": ["gain"]}, [float("inf")])
            assert json.loads(json.dumps(project.telemetry(), allow_nan=False)) == {**EMPTY, "metrics": {"ok": 0.25}}
        finally:
            _command_input.release_command_node("unrelated")
            _command_input.release_command_node("commands")
