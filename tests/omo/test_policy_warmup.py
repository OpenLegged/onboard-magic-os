"""Policy warmup (#32): isolated ONNX Runtime CPU runs before the first step, opt-in only."""

from __future__ import annotations

import json
import os
import socket
from contextlib import closing, contextmanager
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from botlab._control_plan import export_control_plan
from botlab._project import load_project
from botlab.inference import OnnxSessionPool

from omo import _clock as time
from omo import manage, standby
from omo._errors import AuthorityError, OmoError
from omo.acceleration import runtime
from omo.adapter.manifest import ProjectSettings
from omo.contract import JointSample
from omo.real import warmup
from omo.real.worker import open_policy
from tests.omo.test_pluggable_backends import Port, UnifiedBackend, UnifiedSession, accelerator_spec
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_step_wire import STATE

ort = pytest.importorskip("onnxruntime")
onnx = pytest.importorskip("onnx")

CPU = "CPUExecutionProvider"
ASSETS = Path(__file__).parents[1] / "assets"
IDENTITY, NEGATE = ASSETS / "identity.onnx", ASSETS / "negate.onnx"
# Each consecutive q_des stays inside the preset's 10 rad/s slew limit.
POSITIONS = (.05, -.05, .03, -.07, .04, .06)


@pytest.fixture(autouse=True)
def clean_env(monkeypatch):
    for key in (warmup.SETTING, "OMO_ORT_PROVIDER", "OMO_ORT_THREADS"):
        monkeypatch.delenv(key, raising=False)


@pytest.fixture
def released(monkeypatch):
    """Every private binding the warmup makes, and when it lets go of it."""
    from botlab._runtime._processors._ort_binding import _OrtSession

    original, log = _OrtSession.bind, []

    class Tracked:
        def __init__(self, bound):
            self.bound = bound

        def __getattr__(self, name):
            return getattr(self.bound, name)  # a binding of the test's own stays usable

        def run(self):
            return self.bound.run()

        def __del__(self):
            log.append("released")

    monkeypatch.setattr(_OrtSession, "bind", lambda self, shapes: Tracked(original(self, shapes)))
    return log


def _tensor(name, dims):
    return onnx.helper.make_tensor_value_info(name, onnx.TensorProto.FLOAT, dims)


def _save(path, inputs, outputs, nodes):
    graph = onnx.helper.make_graph(nodes, path.stem, inputs, outputs)
    model = onnx.helper.make_model(graph, opset_imports=[onnx.helper.make_opsetid("", 13)])
    model.ir_version = 9
    onnx.checker.check_model(model)
    onnx.save(model, str(path))


@pytest.fixture(scope="module")
def models(tmp_path_factory):
    """Two tiny float32 models: a recurrent state that sums its inputs, and a dynamic input."""
    folder = tmp_path_factory.mktemp("warmup")
    _save(folder / "accum.onnx", [_tensor("obs", [1, 1]), _tensor("state_in", [1, 1])],
           [_tensor("action", [1, 1]), _tensor("state", [1, 1])], [
               onnx.helper.make_node("Add", ["obs", "state_in"], ["action"]),
               onnx.helper.make_node("Add", ["state_in", "obs"], ["state"]),
           ])
    _save(folder / "dynamic.onnx", [_tensor("obs", ["batch", 1])], [_tensor("action", ["batch", 1])],
           [onnx.helper.make_node("Identity", ["obs"], ["action"])])
    return folder


class Clock:
    """Advances by one step per call, so every timed span is exactly that step."""

    def __init__(self, step=1.):
        self.step, self.now = step, 0.

    def __call__(self):
        self.now += self.step
        return self.now


class Lookalike:
    """The ``InferenceSession`` shape, without being botlab's ONNX Runtime binding."""

    info = {"backend": "acme"}

    def get_inputs(self):
        return []

    def get_outputs(self):
        return []

    def get_providers(self):
        return [CPU]

    def get_session_options(self):
        return ort.SessionOptions()

    def bind(self, shapes):
        pytest.fail("the warmup must never bind a custom backend")

    def close(self):
        pass


def _history(positions):
    """What ``accum.onnx`` answers over ``positions`` from a zero state: a float32 running sum."""
    state, expected = np.float32(0), []
    for position in positions:
        position = np.float32(position)
        expected.append(float(position + state))
        state = position + state
    return expected


def _step(link, guard, position):
    """One replayed position through ``link``: its frame once the worker has replied."""
    time.sleep(max(0., link.due - guard.clock()))
    stamp = STATE.stamp + link.sequence * .02
    joints = (JointSample("joint0", position, 0., 0.), JointSample("joint1", 0., 0., 0.))
    state = replace(STATE, stamp=stamp, joints=joints)
    link.request(guard, (state, None, (stamp, stamp), .001), guard.clock())
    deadline = guard.clock() + 2
    frame = None
    while frame is None:
        frame = link.poll(guard)
        assert not link.end, link.end
        assert guard.clock() < deadline, "missing policy frame"
        time.sleep(.001)
    return frame


def _targets(link, guard, positions=POSITIONS):
    return [tuple(t.q_des for _, t in _step(link, guard, position).targets) for position in positions]


def _drive(project, guard, monkeypatch, capsys, *, enabled):
    """One isolated policy over the same replayed positions, with or without the warmup."""
    monkeypatch.setenv("OMO_ORT_PROVIDER", CPU)
    monkeypatch.setenv("OMO_ORT_THREADS", "1")
    if enabled:
        monkeypatch.setenv(warmup.SETTING, "1")
    capsys.readouterr()
    with open_policy(project, lambda: True, guard) as link:
        lines = [line for line in capsys.readouterr().err.splitlines() if line.startswith("omo-")]
        targets, telemetry = [], []
        for position in POSITIONS:
            frame = _step(link, guard, position)
            targets.append(tuple(t.q_des for _, t in frame.targets))
            telemetry.append((link.telemetry["calls"], link.telemetry["inference_ms"]))
    return lines, targets, telemetry


# -- opt-in -------------------------------------------------------------------


@pytest.mark.parametrize(("value", "expected"), [
    (None, False), ("", False), ("0", False), (" off ", False), ("False", False),
    ("1", True), (" on ", True), ("TRUE", True),
])
def test_warmup_is_off_unless_explicitly_enabled(monkeypatch, value, expected):
    if value is not None:
        monkeypatch.setenv(warmup.SETTING, value)
    assert warmup.enabled() is expected
    assert warmup.enabled({}) is False and warmup.enabled({warmup.SETTING: "1"}) is True


@pytest.mark.parametrize("value", ["2", "yes", "enabled", "1.0", "true!"])
def test_a_misspelt_opt_in_is_refused_rather_than_leaving_the_first_frame_cold(value):
    with pytest.raises(OmoError, match=warmup.SETTING):
        warmup.enabled({warmup.SETTING: value})


# -- the session, its bindings and what is skipped ----------------------------


def test_run_binds_privately_and_leaves_the_controllers_buffers_alone(released):
    pool = OnnxSessionPool()
    session = pool.get("policy", str(IDENTITY))
    controller = session.bind({})  # what a ModelProcessor binding holds after a step
    controller.inputs["obs"][:] = .75
    inputs = {name: value.copy() for name, value in controller.inputs.items()}
    outputs = {name: value.copy() for name, value in controller.outputs.items()}

    record = warmup.run(pool, clock=Clock(.001))

    assert record["status"] == "warmed" and record["runs"] == warmup.RUNS
    entry = record["sessions"]["policy"]
    assert entry == {"status": "warmed", "shapes": {"obs": [1, 1]}, "bind_ms": 1., "run_ms": [1., 1.]}
    # The whole cost is on the record: the bind, both runs and the bookkeeping around them.
    assert record["total_ms"] >= entry["bind_ms"] + sum(entry["run_ms"])
    for name, value in inputs.items():
        np.testing.assert_array_equal(controller.inputs[name], value)
    for name, value in outputs.items():
        np.testing.assert_array_equal(controller.outputs[name], value)
    assert pool.peek("policy") is session and released == ["released"]
    assert pool.session_info() == {"policy": {"providers": [CPU], "intra_op_threads": "auto"}}
    controller.run()
    assert controller.outputs["action"].tolist() == [[.75]]


def test_run_skips_accelerators_custom_backends_and_dynamic_shapes(tmp_path, monkeypatch, models, released):
    pool = OnnxSessionPool()
    pool.get("policy", str(IDENTITY))
    pool.get("dynamic", str(models / "dynamic.onnx"))
    session = UnifiedSession([Port("x", [1, 2], type_="tensor(float)")], [Port("y", [1, 2])],
                             {"provider": "AcmeEP", "runtime_version": "1.2.3", "backend": "ignored"})
    monkeypatch.setattr(runtime, "create_backend", lambda name, options: UnifiedBackend(session))
    # The pool's own mapping: a session that did not come from its loader.
    pool._sessions["npu"] = runtime.AcceleratorSession(accelerator_spec(), tmp_path / "model.acme", {})
    pool._sessions["plugin"] = Lookalike()

    record = warmup.run(pool)

    assert record["status"] == "warmed" and released == ["released"]
    assert {key: item["status"] for key, item in record["sessions"].items()} == {
        "policy": "warmed", "npu": "skipped", "plugin": "skipped", "dynamic": "skipped"}
    assert record["sessions"]["npu"]["reason"] == "unsupported session type AcceleratorSession"
    assert record["sessions"]["plugin"]["reason"] == "unsupported session type Lookalike"
    assert (record["sessions"]["dynamic"]["reason"]
            == "input 'obs' has no static shape ['batch', 1]")


def test_run_skips_a_session_that_is_not_cpu_only(monkeypatch, released):
    pool = OnnxSessionPool()
    pool.get("gpu", str(IDENTITY))
    monkeypatch.setattr(ort.InferenceSession, "get_providers",
                        lambda self: ["CUDAExecutionProvider", CPU])
    record = warmup.run(pool)
    assert record["status"] == "skipped" and released == []
    assert record["sessions"] == {"gpu": {"status": "skipped", "reason": f"not CPU-only: ['CUDAExecutionProvider', '{CPU}']"}}


class Raw:
    """What a binding of the right type may wrap when it is not onnxruntime.InferenceSession."""

    def get_providers(self):
        return [CPU]

    def get_inputs(self):
        return [SimpleNamespace(name="obs", shape=[1, 1])]

    def get_session_options(self):
        return ort.SessionOptions()


def test_run_skips_graphs_it_cannot_verify_and_wrappers_it_cannot_look_through(tmp_path, released):
    from botlab._runtime._processors._ort_binding import _OrtSession, bound_session

    pool = OnnxSessionPool()
    pool.get("policy", str(IDENTITY))
    # Random output is stateless in ORT but not deterministic: refused by the graph check.
    noisy = tmp_path / "noisy.onnx"
    _save(noisy, [_tensor("obs", [1, 1])], [_tensor("action", [1, 1])], [
        onnx.helper.make_node("RandomNormal", [], ["noise"], mean=0., scale=1., shape=[1, 1],
                              dtype=onnx.TensorProto.FLOAT),
        onnx.helper.make_node("Add", ["obs", "noise"], ["action"]),
    ])
    pool.get("noisy", str(noisy))
    # The pool's own mapping: ORT built from a path keeps no bytes to verify the graph with,
    # and the right binding type around something that is not an InferenceSession.
    pool._sessions["path"] = bound_session(ort.InferenceSession(str(IDENTITY), providers=[CPU]))
    pool._sessions["raw"] = _OrtSession(Raw())

    record = warmup.run(pool)

    assert {key: item["status"] for key, item in record["sessions"].items()} == {
        "policy": "warmed", "noisy": "skipped", "path": "skipped", "raw": "skipped"}
    refused = "cannot verify a deterministic, stateless CPU graph"
    assert record["sessions"]["noisy"]["reason"] == refused
    assert record["sessions"]["path"]["reason"] == refused
    assert record["sessions"]["raw"]["reason"] == "unsupported ONNX session wrapper"
    assert released == ["released"]


def test_a_project_without_models_reports_nothing_to_warm():
    assert warmup.run(OnnxSessionPool(), clock=Clock(.001)) == {
        "status": "skipped", "runs": warmup.RUNS, "total_ms": 1., "sessions": {}}


# -- failure, cancellation and the budget ---------------------------------------


def test_run_contains_a_failure_and_the_session_still_takes_a_cold_step(monkeypatch, released):
    pool = OnnxSessionPool()
    pool.get("policy", str(IDENTITY))
    pool.get("aux", str(NEGATE))
    original, runs = ort.InferenceSession.run_with_iobinding, []

    def flaky(self, binding):
        runs.append(self)
        if len(runs) == 1:
            raise RuntimeError("boom")
        return original(self, binding)

    monkeypatch.setattr(ort.InferenceSession, "run_with_iobinding", flaky)
    record = warmup.run(pool)
    assert record["status"] == "failed"
    assert record["sessions"]["policy"] == {"status": "failed", "reason": "RuntimeError: boom"}
    assert record["sessions"]["aux"]["status"] == "warmed"
    assert released == ["released", "released"]  # the failed binding went too
    # What the policy does next: bind and run, cold, on the same session.
    cold = pool.peek("policy").bind({})
    cold.inputs["obs"][:] = .75
    cold.run()
    assert cold.outputs["action"].tolist() == [[.75]]


def test_run_stops_when_the_sender_stops_waiting_and_leaves_the_eof_to_the_step_loop(released):
    pool = OnnxSessionPool()
    pool.get("policy", str(IDENTITY))
    pool.get("aux", str(NEGATE))
    local, peer = socket.socketpair()
    try:
        assert warmup.run(pool, channel=local)["status"] == "warmed"
        assert released == ["released", "released"]
        peer.close()  # open_policy gave up: its end of the control channel is gone
        record = warmup.run(pool, channel=local, clock=Clock(.001))
        assert local.recv(1) == b""  # looked at, never read: the step loop sees the EOF
    finally:
        local.close()
    assert record["status"] == "cancelled" and record["total_ms"] == 1.
    assert record["reason"] == "the sender stopped waiting for ready"
    assert record["sessions"] == {key: {"status": "cancelled", "reason": record["reason"]}
                                  for key in ("policy", "aux")}
    assert released == ["released", "released"]


def test_run_stops_at_its_budget_between_sessions():
    pool = OnnxSessionPool()
    pool.get("policy", str(IDENTITY))
    pool.get("aux", str(NEGATE))
    record = warmup.run(pool, clock=Clock(), budget_s=1.5)
    assert record["status"] == "deadline" and record["reason"] == "stopped at the 1.5 s budget"
    assert record["sessions"]["policy"]["status"] == "warmed"
    assert record["sessions"]["aux"] == {"status": "deadline", "reason": record["reason"]}


# -- the controller's own state and history -------------------------------------


def test_graph_node_keeps_its_binding_state_and_history_through_a_warmup(models):
    from botlab._runtime._processors._model import ModelProcessor

    def node(pool, observed):
        processor = ModelProcessor(session_pool=pool)
        processor.add_inference_observer(lambda *args: observed.append(args[2]["obs"].copy()))
        processor.init({"nodeId": "accum", "resourceId": "accum",
                        "modelPath": str(models / "accum.onnx")}, [1])
        return processor

    pools = OnnxSessionPool(), OnnxSessionPool()
    observed = [], []
    warmed, reference = (node(pool, seen) for pool, seen in zip(pools, observed))
    actions = []
    for processor in (warmed, reference):
        processor.compute([np.array([.5], np.float32)])
        actions.append([processor.output_buffers[0].tolist()])
    binding = warmed._binding
    state = warmed._recurrent_states[0].buffer.copy()
    inputs = {name: value.copy() for name, value in binding.bound.inputs.items()}
    outputs = {name: value.copy() for name, value in binding.bound.outputs.items()}
    action = warmed.output_buffers[0].copy()

    record = warmup.run(pools[0])

    assert record["sessions"]["accum"]["status"] == "warmed"
    assert record["sessions"]["accum"]["shapes"] == {"obs": [1, 1], "state_in": [1, 1]}
    # The node is as its first step left it, and nothing counted the warmup as an inference.
    assert warmed._binding is binding and warmed._step_count == 1 and len(observed[0]) == 1
    np.testing.assert_array_equal(warmed._recurrent_states[0].buffer, state)
    for name, value in inputs.items():
        np.testing.assert_array_equal(binding.bound.inputs[name], value)
    for name, value in outputs.items():
        np.testing.assert_array_equal(binding.bound.outputs[name], value)
    np.testing.assert_array_equal(warmed.output_buffers[0], action)
    # Its next steps continue that history, step for step, like a node that never warmed.
    for position in (.25, -1., .125):
        for index, processor in enumerate((warmed, reference)):
            processor.compute([np.array([position], np.float32)])
            actions[index].append(processor.output_buffers[0].tolist())
        np.testing.assert_array_equal(warmed._recurrent_states[0].buffer,
                                      reference._recurrent_states[0].buffer)
    expected = [[value] for value in _history((.5, .25, -1., .125))]
    assert actions == [expected, expected]
    assert observed[0] == observed[1] and len(observed[0]) == 4


# -- the isolated policy, before takeover ---------------------------------------


def test_isolated_policy_reports_its_warmup_and_matches_a_cold_first_target_and_history(
    project, rig, models, monkeypatch, capsys,
):
    (project / "accum.onnx").write_bytes((models / "accum.onnx").read_bytes())
    controller = project / "controller.py"
    source = controller.read_text().replace("import Robot", "import Model, concat, Robot")
    source = source.replace(
        "constant([0.9, -1.4])",
        'concat([Model("accum.onnx")(robot.joint_position().at(0)), constant([0])])',
    )
    controller.write_text(source)
    guard = arm(rig)
    guard.clock = time.monotonic

    cold = _drive(project, guard, monkeypatch, capsys, enabled=False)
    warm = _drive(project, guard, monkeypatch, capsys, enabled=True)

    inference = f'omo-inference: {json.dumps({"accum.onnx": {"providers": [CPU], "intra_op_threads": 1}})}'
    assert cold[0] == [inference]  # Off by default: not even a line.
    assert warm[0][0] == inference and warm[0][1].startswith("omo-warmup: ")
    report = json.loads(warm[0][1][len("omo-warmup: "):])
    assert report["status"] == "warmed" and report["runs"] == warmup.RUNS
    (entry,) = report["sessions"].values()
    assert entry["status"] == "warmed" and entry["shapes"] == {"obs": [1, 1], "state_in": [1, 1]}
    assert len(entry["run_ms"]) == warmup.RUNS and 0 <= sum(entry["run_ms"]) <= report["total_ms"]
    # The first target, then the recurrent history: the same either way, and as the model says.
    for _, targets, telemetry in (cold, warm):
        assert [target[0] for target in targets] == pytest.approx(_history(POSITIONS), rel=1e-6)
        assert {target[1] for target in targets} == {0.}
        assert [calls for calls, _ in telemetry] == [1] * len(POSITIONS)
        assert all(ms > 0 for _, ms in telemetry)
    assert cold[1] == warm[1]


def test_a_cancelled_startup_with_the_warmup_enabled_never_reaches_takeover(project, rig, monkeypatch):
    monkeypatch.setenv(warmup.SETTING, "1")
    with pytest.raises(AuthorityError, match="startup failed or cancelled"):
        with open_policy(project, lambda: False, rig.guard):
            pytest.fail("a cancelled handshake cannot reach the sender")


# The keeper's worker exports a plan first, so the model is declared as a project resource.
PREPARED = '''from botlab import PolicyController, Robot, Model, concat, constant, project

project("OMO arm", control_hz=50, physics_hz=200)
robot = Robot("robot.xml", preset="arm.preset.yaml")
model = Model("assets/accum.onnx")


def create_controller(sim):
    return PolicyController(robot, target=concat([model(robot.joint_position().at(0)), constant([0])]).action())
'''


@pytest.mark.skipif(not standby.SUPPORTED, reason="needs local descriptor passing")
def test_prepared_worker_warms_each_run_then_returns_to_the_keeper_cleanly(project, rig, models, capsys):
    """Normal exit: after a warmed run the same process serves the next, from a fresh session."""
    (project / "assets").mkdir()
    (project / "assets/accum.onnx").write_bytes((models / "accum.onnx").read_bytes())
    (project / "controller.py").write_text(PREPARED)
    (project / "botlab.identity.json").write_text('{"id":"arm"}')
    (project / "control-plan.json").write_bytes(export_control_plan(load_project(project)))
    guard = rig.guard
    guard.clock = time.monotonic
    key = ("arm", "version")
    env = manage._host_environment(ort_threads=ProjectSettings().ort_threads)
    env["OMO_POLICY_WARMUP"] = "1"  # what the keeper hands its worker from the service environment

    @contextmanager
    def prepare(selected):
        assert selected == key
        yield project, env, ProjectSettings(), {}, manage._ORPHAN_GUARD, standby.PreparedModels([], None, {})

    reports, histories = [], []
    with closing(standby.Standby()) as pool:
        pool.select(key, prepare)
        worker = pool.worker
        assert worker.ready.wait(30)
        process = worker.process
        for generation in (1, 2):
            guard.generation, guard.session = generation, f"new-{generation}"
            reader, writer = os.pipe()  # the keyboard descriptor the launcher owns
            capsys.readouterr()
            try:
                with worker.policy(reader) as fds:
                    # Stand in for the two descriptors inherited by the sender process.
                    inherited = [os.dup(fd) for fd in fds]
                with open_policy(project, lambda: True, guard, warm_policy=inherited) as link:
                    assert link.process is None and not link.keyboard
                    [line] = [text for text in capsys.readouterr().err.splitlines()
                              if text.startswith("omo-warmup: ")]
                    reports.append(json.loads(line[len("omo-warmup: "):]))
                    histories.append(_targets(link, guard, POSITIONS[:3]))
            finally:
                os.close(reader)
                os.close(writer)
            assert worker.job.done.wait(3) and worker.job.code == 0
            assert worker.ready.wait(10)
        assert worker.process is process
    assert all(report["status"] == "warmed" and list(report["sessions"]) == ["assets/accum.onnx"]
               for report in reports)
    # The recurrent state starts from zero in each run: nothing of the earlier one carried over.
    assert histories == [[(value, 0.) for value in _history(POSITIONS[:3])]] * 2
