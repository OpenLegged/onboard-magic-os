"""Runtime measurements: controller telemetry, sensor policy isolation and the in-memory bus."""

from __future__ import annotations

import json
from contextlib import closing, contextmanager
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from omo import _clock as time
from omo._errors import AuthorityError
from omo.adapter import load_manifest
from omo.botlab_project import CompiledProject
from omo.bus import MemoryBus
from omo.real.worker import open_policy
from omo.sim import SimAdapter
from tests.omo.conftest import profile_path, write_arm_project
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_step_wire import STATE

# -- project metrics --------------------------------------------------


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
        assert second == {
            **first, "readback": {"gain": 0}, "metrics": {"input": 0, "prediction": 1},
            "calls": 0, "inference_ms": 0.0,
        }
        assert first["metrics"]["input"] == 1
        project.compute(state, simulation=True)
        third = project.telemetry()
        assert third["calls"] == 1 and third["inference_ms"] > 0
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
        assert project.telemetry()["calls"] == 0
        assert project.telemetry()["inference_ms"] == 0.0


def test_failed_run_is_not_counted(tmp_path, monkeypatch):
    def fail(*args):
        raise RuntimeError("test inference failed")

    with arm(tmp_path, 'actor(value, call_id="actor")') as (project, state):
        project.compute(state, simulation=True)
        before = project.telemetry()
        processor = project._run.session.compiled_plans()[0]["executor"].get_processor("actor")
        monkeypatch.setattr(processor._binding, "bound", SimpleNamespace(run=fail))
        with pytest.raises(ValueError, match="test inference failed"):
            project.compute(state, simulation=True)
        assert project.telemetry() == before


def test_only_finite_project_scalars_are_serialized(tmp_path):
    with arm(tmp_path, "value") as (project, state):
        result = project.compute(state, simulation=True)
        result.metrics.clear()
        result.metrics.update({"ok": 0.25, "bad": float("nan"), "invalid": True})
        result.readback["gain"] = float("inf")
        assert json.loads(json.dumps(project.telemetry(), allow_nan=False)) == {**EMPTY, "metrics": {"ok": 0.25}}

# -- sensor policy ----------------------------------------------------


@pytest.fixture
def pressure(project, rig):
    source = project / "controller.py"
    text = source.read_text().replace("import Robot", "import concat, Robot")
    source.write_text(text.replace("target=constant([0.9, -1.4]).action()",
                                   'target=concat([robot.sensor_data("pressure", size=1), constant([0])]).action()'))
    profile = profile_path(project)
    doc = yaml.safe_load(profile.read_text())
    io = doc["io"]
    del io["inputs"]["imu"], doc["calibration"]["imu"]
    io["clocks"] = {"joints": "ros", "pad": "ros"}
    io["inputs"]["pad"] = dict(sensor="pressure", size=1, field="data", node="/bench/driver",
                               topic="/bench/pad", type="example_msgs/msg/Reading",
                               fields={"stamp": "header.stamp"})
    profile.write_text(yaml.safe_dump(doc))
    guard = rig.guard
    guard.manifest = load_manifest(project).for_live("demo")
    guard.clock = time.monotonic
    return project, guard


def test_hardware_only_sensor_passes_from_sender_to_isolated_policy_without_imu(pressure):
    folder, guard = pressure
    assert guard.manifest.input_roles == ("joint_state",)
    with open_policy(folder, lambda: True, guard) as link:
        state = replace(STATE, inputs=STATE.inputs[:1], imu=None, measurements={"pressure": (.125,)})
        link.request(guard, (state, None, (state.stamp,), .001), guard.clock())
        until = guard.clock() + 2
        while guard.clock() < until:
            frame = link.poll(guard)
            if frame or link.end:
                break
            time.sleep(.001)
        assert frame, link.end
        assert [t.q_des for _, t in frame.targets] == [.125, 0.]


def test_worker_refuses_sensor_layout_disagreement_at_handshake(pressure):
    folder, guard = pressure
    guard.manifest.document["io"]["inputs"]["pad"]["sensor"] = "humidity"
    with pytest.raises(AuthorityError, match="layouts differ"):
        with open_policy(folder, lambda: True, guard):
            pytest.fail("mismatched sensor names reached a live session")

# -- memory bus -------------------------------------------------------


def test_a_message_waits_for_a_spin_and_time_waits_too():
    bus = MemoryBus()
    got = []
    bus.subscribe("state", got.append)
    bus.publish("state", "one")
    bus.publish("state", "two")
    assert (got, bus.now) == ([], 0.0)
    bus.spin(0.5)
    assert (got, bus.now) == (["one", "two"], 0.5)


def test_what_a_delivery_publishes_is_delivered_in_the_same_spin():
    bus = MemoryBus()
    bus.subscribe("ping", lambda text: bus.publish("pong", text + "!"))
    got = []
    bus.subscribe("pong", got.append)
    bus.publish("ping", "ping")
    bus.spin(0.1)
    assert got == ["ping!"]


def test_a_kept_message_reaches_a_subscriber_that_joins_late_and_others_do_not():
    bus = MemoryBus()
    bus.publish("info", "kept", keep=True)
    bus.publish("state", "missed")
    late, kept = [], []
    bus.subscribe("state", late.append)
    bus.subscribe("info", kept.append, keep=True)
    assert (late, kept) == ([], ["kept"])


def test_a_timer_runs_when_its_time_comes_within_a_spin():
    bus = MemoryBus()
    fired = []
    bus.every(0.02, lambda: fired.append(bus.now))
    bus.spin(0.01)
    assert (fired, bus.now) == ([], 0.01)
    bus.spin(0.045)
    assert fired == [0.02, 0.04]
    assert bus.now == pytest.approx(0.055)


def test_a_cut_bus_still_hands_over_what_was_published_before_the_cut():
    bus = MemoryBus()
    got, fired = [], []
    bus.subscribe("state", got.append)
    bus.every(0.01, lambda: fired.append(1))
    bus.publish("state", "already on the wire")
    bus.cut()
    bus.publish("state", "too late")
    bus.spin(1.0)
    assert (got, fired, bus.now) == (["already on the wire"], [], 1.0)


@pytest.mark.parametrize("call", [lambda bus: bus.spin(0), lambda bus: bus.spin(-1.0), lambda bus: bus.every(0, print)])
def test_time_and_periods_must_be_positive(call):
    with pytest.raises(ValueError):
        call(MemoryBus())
