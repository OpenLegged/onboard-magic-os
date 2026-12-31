"""One controller trajectory on both runtimes, recorded and compared step by step (#6).

The web end is BotLab's own TypeScript controller session: ``runtime_capture.mjs`` runs the
``LocalControllerSession`` the simulation worker steps, with the MuJoCo host's own
``collectObservationBatch`` reading each step's physics and the plan's ONNX models on
onnxruntime-web's WASM backend, straight out of the checkout. The native end is OMO's
``CompiledProject`` on its local simulation backend: the same plan, fed by
``omo.observations`` from the ``RobotState`` the ``SimAdapter`` snapshots, and run by the
pinned botlab-python. That backend, not web HIL, is the native counterpart of the page's
controller: web HIL has the page run the scene readers (base state, body queries) and ship
their slots, while here both ends compute every observation from the same physics. Neither
end is imitated; a missing checkout skips the web end rather than standing in for it.

Both replay one recorded canonical example: the physics of a real MuJoCo rollout of the
project under its native controller, with the keys a user held, the parameters they set and
a reset in the middle. Three projects: one controller with everything it keeps between
steps; two controllers on one scene, each cross-reading the other; a policy whose action
goes through an ONNX model. The two traces follow the ``omo-runtime-trace`` format and go
through ``scripts.compare_runtime.compare_trace``, which names the first step, node or
field where the ends diverge. Compared per step: the inputs exactly; every plan node's
output buffers, each controller's action, the state machines' states, the metrics and the
model call counts within 1e-6; the durations only as valid samples. Not executed here:
cameras and scans (a renderer or a simulator stream), and the wire
(``test_template_parity``).
"""

from __future__ import annotations

import base64
import json
import os
import re
import subprocess
from contextlib import closing
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from omo._clock import monotonic
from omo.botlab_project import CompiledProject
from omo.contract import ACTIVE, IDLE, RobotState
from scripts import compare_runtime as compare
from tests.omo.conftest import ARM_CONFIG, MAIN, arm_xml
from tests.omo.test_robot_scope import PENDULUM_MJCF

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")
pytest.importorskip("numba")

HARNESS = Path(__file__).with_name("runtime_capture.mjs")
ASSETS = Path(__file__).parents[1] / "assets"
IDENTITY = ASSETS / "identity.onnx"
NODE_TIMEOUT = 180
PERIOD = 0.02
CONTROLLERS = {"single": 1, "group": 2, "policy": 1}

# Two joints under gravity on a fixed base: the base readers (height, angular velocity,
# projected gravity, a body query) take sim_data the page sends beside qpos and qvel. The
# action sums what the runtimes keep between steps: the last action, a delay, a history
# window, a keyboard ramp, a step clock and a state machine.
SINGLE_CONTROLLER = '''from botlab import (
    PolicyController, Robot, clock, delay, history, project, state_machine,
)

project("Capture arm", control_hz=50, physics_hz=200,
        parameters={"bias": {"default": 0.25, "range": [-1.0, 1.0]}})
robot = Robot("robot.xml", config=ARM_CONFIG)


def create_controller(sim):
    bias = robot.commands("bias", 0.0, keyboard={
        "bindings": {"bias": {"increase": "KeyW", "decrease": "KeyS"}}}, ramp_rate=2.0)
    mode = robot.commands(keyboard={"mappings": [
        {"key": "KeyR", "value": 1, "label": "run"}, {"key": "KeyT", "value": 2, "label": "test"}]})
    phase = state_machine(mode, initial=0, transitions=[
        {"from": 0, "to": 1, "command": 1},
        {"from": 1, "to": 2, "after_steps": 3},
        {"from": 2, "to": 0, "command": 2},
    ])
    target = (robot.joint_position() + robot.last_action() * 0.5
              + delay(robot.joint_velocity(), 2) * 0.25 + bias.at(0) * 0.5
              + history(robot.joint_position(), 2).at(1) * 0.1
              + phase.state * 0.05 + clock(unit="steps") * 0.001).action()
    return PolicyController(robot, target=target, kp=10.0, kd=0.5, effort_limit=5.0, metrics={
        "height": robot.base_height(),
        "spin": robot.base_angular_velocity().at(2),
        "gravity": robot.projected_gravity().at(2),
        "base_z": robot.body_position("root").at(2),
        "bias": bias.at(0),
        "phase": phase.state,
    })
'''

# Two floating pendulums, one plan per robot, each reading the other's joint: a controller
# group whose members own distinct slices of one scene and cross-read outside their own.
GROUP_CONTROLLER = '''from botlab import (
    PolicyController, Robot, clock, delay, history, project, state_machine,
)

project("Capture pair", control_hz=50, physics_hz=200,
        parameters={"bias": {"default": 0.25, "range": [-1.0, 1.0]}})


def pendulum(name, x, z):
    return Robot("robot.xml", name=name, config={
        "actionDimension": 1, "jointQposOffset": 7, "jointQvelOffset": 6,
        "defaultJointPositions": [0.0], "actionScale": 1.0, "spawnPosition": [x, 0.0, z],
    })


first = pendulum("first", 0.0, 2.0)
second = pendulum("second", 1.0, 3.0)


def create_controller(sim):
    def controller(robot, other, keys, run, test):
        command = robot.commands("bias", keyboard={"bindings": {"bias": keys}}, ramp_rate=2.0)
        mode = robot.commands(keyboard={"mappings": [{"key": run, "value": 1}, {"key": test, "value": 2}]})
        phase = state_machine(mode, initial=0, transitions=[
            {"from": 0, "to": 1, "command": 1},
            {"from": 1, "to": 2, "after_steps": 3},
            {"from": 2, "to": 0, "command": 2},
        ])
        target = (robot.qpos([7]) + robot.last_action() * 0.5 + delay(robot.qvel([6]), 2) * 0.25
                  + command.at(0) * 0.5 + other.qvel([6]) * 0.1
                  + history(robot.base_height(), 3).at(0) * 0.2 + phase.state * 0.05
                  + clock(unit="steps") * 0.001).action()
        return PolicyController(robot, target=target, kp=5.0, kd=1.0, effort_limit=10.0, metrics={
            robot.id + "_height": robot.base_height(),
            robot.id + "_bias": command.at(0),
            robot.id + "_phase": phase.state,
        })

    return [controller(second, first, {"increase": "KeyI", "decrease": "KeyK"}, "KeyU", "KeyY"),
            controller(first, second, {"increase": "KeyW", "decrease": "KeyS"}, "KeyR", "KeyT")]
'''

# An ONNX policy in the loop: the arm's first joint goes through the shipped identity model on
# both runtimes — onnxruntime natively, onnxruntime-web's WASM in the page — so the model's
# input, output and call count are part of what the ends must agree on.
POLICY_CONTROLLER = '''from botlab import Model, PolicyController, Robot, clock, concat, history, project

project("Capture policy", control_hz=50, physics_hz=200)
robot = Robot("robot.xml", config=ARM_CONFIG)
policy = Model("assets/identity.onnx", name="policy")


def create_controller(sim):
    action = policy(robot.joint_position().at(0))
    target = (concat([action, history(robot.joint_position(), 2).at(1)]) + robot.last_action() * 0.5
              + clock(unit="steps") * 0.001).action()
    return PolicyController(robot, target=target, kp=10.0, kd=0.5, effort_limit=5.0, metrics={
        "action": action,
        "height": robot.base_height(),
    })
'''

#: What the user does, one entry per control period: the keys held, the parameters changed
#: before the period (``None`` leaves them), and whether the simulation was reset first.
#: ``W``/``S`` and ``I``/``K`` drive the two robots' bias axes, ``R``/``T`` and ``U``/``Y``
#: their state machines (the arm's one machine takes ``R``/``T``).
SCRIPT = [
    ([], None, False),
    (["KeyW", "KeyI"], None, False),
    (["KeyW"], None, False),
    (["KeyW", "KeyR", "KeyU"], None, False),
    ([], None, False),
    ([], {"bias": 0.5}, False),
    (["KeyS", "KeyK"], None, False),
    (["KeyS"], None, False),
    ([], None, False),
    (["KeyT"], None, False),
    ([], None, True),
    (["KeyW", "KeyR", "KeyU"], None, False),
    (["KeyW"], None, False),
    ([], None, False),
    (["KeyY"], None, False),
    ([], {"bias": -0.75}, False),
    (["KeyI"], None, False),
    ([], None, False),
    (["KeyS"], None, False),
    ([], None, False),
]
RESET_AT = next(i for i, (keys, changed, reset) in enumerate(SCRIPT) if reset)


def checkout() -> Path:
    root = Path(__file__).resolve().parents[2]
    named = os.getenv("BOTLAB_CHECKOUT") or os.getenv("BOTLAB_ENGINE_REPO")
    engine = Path(named) if named else root.parent / "BotLab"
    if not (engine / "src/domain/runtime/controlLoop/controllerSession.ts").is_file():
        if named or os.getenv("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
            pytest.fail(f"BotLab checkout has no TypeScript controller session at {engine}")
        pytest.skip("set BOTLAB_CHECKOUT to capture the web controller's trajectory")
    return engine.resolve()


def write_project(folder: Path, robot: str, controller: str, *, config=None, files=()) -> Path:
    folder = folder.resolve()  # opening the project changes the working directory
    folder.mkdir(parents=True)
    (folder / "robot.xml").write_text(robot, encoding="utf-8")
    (folder / "controller.py").write_text(controller.replace("ARM_CONFIG", repr(config)), encoding="utf-8")
    (folder / "main.py").write_text(MAIN, encoding="utf-8")
    for name, content in files:
        (folder / name).parent.mkdir(parents=True, exist_ok=True)
        (folder / name).write_bytes(content)
    return folder


def project_of(kind: str, folder: Path) -> Path:
    if kind == "group":
        return write_project(folder, PENDULUM_MJCF, GROUP_CONTROLLER)
    controller = {"single": SINGLE_CONTROLLER, "policy": POLICY_CONTROLLER}[kind]
    files = [("assets/identity.onnx", IDENTITY.read_bytes())] if kind == "policy" else []
    return write_project(folder, arm_xml(), controller, config=ARM_CONFIG, files=files)


# -- the recorded example -------------------------------------------------------


def record(folder: Path) -> list[dict]:
    """The scene of the example as the native headless runtime produces it: at every
    control boundary, before the controller reads it, where the physics is — with the keys
    held, the parameters in force and whether the period began with a reset."""
    import mujoco
    from botlab import open_headless
    from botlab._runtime import _command_input

    from omo.contract import SIM_DATA_SHAPES

    with open_headless(folder) as run:
        sample, entries = run.session._sample_native, []
        names = [name for name in SIM_DATA_SHAPES if hasattr(run.physics.data, name)]

        def capture(last_action, parameters_reader):
            data = run.physics.data
            mujoco.mj_forward(run.physics.model, data)
            entries.append({
                "time": float(data.time),
                "qpos": [float(value) for value in data.qpos],
                "qvel": [float(value) for value in data.qvel],
                "data": {name: [float(value) for value in getattr(data, name).ravel()] for name in names},
            })
            return sample(last_action, parameters_reader)

        run.session._sample_native = capture
        parameters = {name: spec["default"] for name, spec in run.manifest["parameters"].items()}
        tick = -1
        for keys, changed, reset in SCRIPT:
            moved = changed is not None and set(changed) <= set(parameters)  # a project may declare no such slider
            if reset:
                run.reset()
            if moved:
                for name, value in changed.items():
                    run.set_parameter(name, value)
            _command_input.set_pressed_keys(keys)
            run.step()
            tick = 0 if reset or tick < 0 else tick + 1
            if moved:
                parameters.update(changed)
            entries[-1].update(index=tick, reset=reset or tick == 0, keys=list(keys), parameters=dict(parameters))
        assert len(entries) == len(SCRIPT)
    return entries


# -- the native end ---------------------------------------------------------------


def structural(model) -> dict:
    """The MuJoCo model as the web host's physics readers consult it: its integer tables."""
    tables = {}
    for name in dir(model):
        if name.startswith("_"):
            continue
        try:
            value = getattr(model, name)
        except Exception:  # a model attribute that refuses to be read is not a table
            continue
        if isinstance(value, int) and not isinstance(value, bool):
            tables[name] = value
        elif isinstance(value, np.ndarray) and value.dtype.kind in "iu" and value.size <= 4096:
            tables[name] = value.tolist()
    tables["names"] = base64.b64encode(model.names).decode("ascii")
    return tables


def native_trace(folder: Path, scene: list) -> tuple[dict, dict]:
    """Replay the recorded example through OMO's own compute path — the local simulation
    backend, where the graph reads the whole scene itself — and describe the project for the
    web end on the way: the plan envelope, the resources, the scopes."""
    import sys

    from botlab._project import load_project

    from omo.sim import SimAdapter

    path = list(sys.path)  # loading a project puts its folder first; the run leaves it there
    try:
        loaded = load_project(folder)
    finally:
        sys.path[:] = path
    plan, manifest = loaded.compiled_plan, loaded.manifest
    assert plan is not None, "the example must compile to a static plan"
    entries = plan["controllers"] if "controllers" in plan else [plan]
    controllers = [entry["robot"] for entry in entries]
    grouped = len(entries) > 1
    defaults = {name: spec["default"] for name, spec in manifest["parameters"].items()}
    with closing(CompiledProject(folder)) as project:
        model, data = project.physics.model, project.physics.data
        project.prepare()
        project.reset(reset_physics=False)
        session = project.session
        plans = session.compiled_plans()
        # A single plan's executor names no robot; the envelope does.
        assert [item["robot_id"] for item in plans] == [robot if grouped else None for robot in controllers]
        # Everything the graph reads of the scene is in the recording.
        assert set(project.observations.sim_fields) <= set(scene[0]["data"]), sorted(project.observations.sim_fields)
        sim = SimAdapter(model, data)
        resources, scopes, robots, defaults_by_robot = [], {}, [], {}
        # The models the plan runs, by resource, as the page loads them from the project.
        resources += [{"id": item["id"], "kind": item["kind"], "config": item["config"]}
                      for item in manifest["resources"] if item["kind"] == "model"]
        models = [{"id": item["id"], "path": str(folder / item["source"])}
                  for item in manifest["resources"] if item["kind"] == "model"]
        for item in project.robot_resources:
            resolved = session.preset_resolution(item["id"])
            resources.append({"id": item["id"], "kind": item["kind"], "config": item["config"],
                              "effectiveConfig": resolved.effective})
            layout = project.physics.robot_layout(item["id"])
            scopes[item["id"]] = {
                "qposStart": layout["qpos_start"], "qvelStart": layout["qvel_start"],
                "actuatorStart": layout["actuator_start"], "namePrefix": layout["name_prefix"],
            }
            robots.append({"id": item["id"], "config": item["config"]})
            defaults_by_robot[item["id"]] = resolved.effective["defaultJointPositions"]
        spec = {
            "format": compare.FORMAT, "version": 1,
            "run": {"control_hz": project.control_hz, "dt": PERIOD, "parameters": defaults},
            "controllers": controllers,
            "declaration": {"version": plan["version"], "nodes": declaration_nodes(entries)},
            "plan": plan, "resources": resources, "models": models,
            "defaultJointPositions": defaults_by_robot,
            "layout": {"robots": robots, "robotScopes": scopes, "nq": model.nq, "nv": model.nv, "nu": model.nu},
            "model": structural(model),
            "steps": [dict(step, dt=PERIOD) for step in scene],
        }
        trace = {"format": compare.FORMAT, "version": 1, "run": spec["run"], "controllers": controllers,
                 "declaration": dict(spec["declaration"]), "steps": []}
        generation, requested = 1, Requested()
        for step in scene:
            if step["reset"] and trace["steps"]:
                project.reset(reset_physics=False)
                generation += 1
            requested.stamp = step["time"]
            started = monotonic()
            result = project.compute(state_of(sim, step, generation), simulation=True, reset=requested)
            compute_ms = (monotonic() - started) * 1000
            trace["steps"].append({
                "index": step["index"], "time": step["time"], "dt": PERIOD, "reset": step["reset"],
                "inputs": {"qpos": step["qpos"], "qvel": step["qvel"], "data": step["data"],
                           "keys": step["keys"], "parameters": step["parameters"]},
                "nodes": native_nodes(plans, entries, grouped),
                "output": native_output(plans, controllers),
                "events": native_events(result, requested.reasons),
                "metrics": {"values": result.metrics, "calls": result.calls,
                            "inference_ms": result.inference_ms, "compute_ms": compute_ms},
            })
            trace["declaration"]["claimed_keys"] = sorted(result.claimed_keys)
            requested.reasons.clear()
    return trace, spec


class Requested:
    """``CompiledProject.compute(reset=...)``: the resets the controller asks for during a
    step, answering each with the recorded time the step restarts at."""

    stamp = 0.0

    def __init__(self):
        self.reasons = []

    def __call__(self, reason, motion):
        self.reasons.append(reason)
        return self.stamp


def state_of(sim, step: dict, generation: int) -> RobotState:
    """The state the local simulation adapter snapshots at a control boundary (``SimAdapter``),
    with the recorded scene in place of its own physics."""
    import mujoco

    data = sim.data
    data.qpos[:] = step["qpos"]
    data.qvel[:] = step["qvel"]
    data.time = step["time"]
    mujoco.mj_forward(sim.model, data)
    return replace(
        sim.snapshot(),
        stamp=step["time"], status=ACTIVE if step["index"] else IDLE,
        session="capture" if step["index"] else None,
        controls=({"type": "keys", "pressed": list(step["keys"])},),
        parameters=step["parameters"] or None,
        sim_data={name: tuple(values) for name, values in step["data"].items()},
    )


def declaration_nodes(entries) -> dict:
    """Every plan node by the id the runtimes share: a group member's carry their owner."""
    nodes = {}
    for index, entry in enumerate(entries, start=1):
        prefix = f"controller-{index}:" if len(entries) > 1 else ""
        for node in entry["nodes"]:
            nodes[prefix + node["id"]] = node["type"]
    return nodes


def native_nodes(plans, entries, grouped) -> dict:
    """What every plan node emitted this step, read from the executor's own processors
    under the plan-local id each compiled it with."""
    nodes = {}
    for index, (plan, entry) in enumerate(zip(plans, entries), start=1):
        prefix = f"controller-{index}:" if grouped else ""
        for node in entry["nodes"]:
            processor = plan["executor"].get_processor(node["id"])
            nodes[prefix + node["id"]] = {
                "type": node["type"],
                "outputs": [[float(value) for value in np.ravel(buffer)] for buffer in processor.output_buffers],
            }
    return nodes


def native_output(plans, controllers) -> dict:
    """Each controller's action as the wire's ControllerAction: its raw ctrl vector, or the
    PD processor's own substep view with robot-local indices, as the page receives it."""
    from botlab._control import PD_COLUMNS

    output = {}
    for plan, robot in zip(plans, controllers):
        spec, executor = plan["output"], plan["executor"]
        if spec.get("kind") == "raw":
            buffer = executor.get_processor(spec["controlNodeId"]).output_buffers[int(spec.get("controlOutputSlot") or 0)]
            output[robot] = {"ctrl": [float(value) for value in np.ravel(buffer)]}
            continue
        view = executor.get_processor(spec["pdNodeId"]).get_substep_pd()
        pd = {name: [float(value) for value in view[key]] for name, key in PD_COLUMNS.items() if key in view}
        if "tau_ff" in view:
            pd["tauFf"] = [float(value) for value in view["tau_ff"]]
        output[robot] = {"substepPd": pd}
    return output


def event_key(event: dict) -> tuple:
    """Events in one order whatever order the controllers reported them in."""
    return (event["kind"], event["node"], event["code"], event["steps"])


def native_events(result, requested) -> list:
    events = [{"kind": "state", "node": item["nodeId"], "code": item["stateCode"], "steps": item["elapsedSteps"]}
              for item in result.decisions]
    events += [{"kind": "reset", "node": reason, "code": 0, "steps": 0} for reason in requested]
    return sorted(events, key=event_key)


# -- the web end --------------------------------------------------------------------


def web_trace(engine: Path, spec: dict, tmp_path: Path) -> dict:
    spec_file = tmp_path / "spec.json"
    spec_file.write_text(json.dumps(spec), encoding="utf-8")
    result = subprocess.run(
        ["node", str(HARNESS), str(engine / "src"), str(spec_file)],
        text=True, capture_output=True, timeout=NODE_TIMEOUT,
    )
    assert result.returncode == 0, result.stderr[-3000:]
    return json.loads(result.stdout)


def capture(kind: str, tmp_path: Path) -> tuple:
    """The recorded example of a project, its native trace, and the spec the web end replays."""
    folder = project_of(kind, tmp_path / kind)
    scene = record(folder)
    native, spec = native_trace(folder, scene)
    return folder, scene, native, spec


@pytest.fixture(params=sorted(CONTROLLERS))
def example(request, tmp_path):
    checkout()  # before the recording: without the web end there is nothing to compare
    return request.param, *capture(request.param, tmp_path)


def test_web_and_native_controllers_agree_step_by_step(example):
    kind, folder, scene, native, spec = example
    engine = checkout()
    web = web_trace(engine, spec, folder.parent)

    assert len(web["steps"]) == len(native["steps"]) == len(SCRIPT)
    assert web["controllers"] == native["controllers"] == spec["controllers"]
    assert len(spec["controllers"]) == CONTROLLERS[kind]
    indices = [step["index"] for step in native["steps"]]
    assert indices == [*range(RESET_AT), *range(len(SCRIPT) - RESET_AT)]
    assert [step["reset"] for step in native["steps"]].count(True) == 2  # the start and the reset
    # The example moves — the actions differ across its steps, so an end that computed one
    # constant action cannot pass as the other — and it keeps state: the history windows fill
    # (and the state machines move, where the project has them), and the period after the
    # reset sees what the first period did, from the restored physics.
    steps = native["steps"]
    outputs = {json.dumps(step["output"], sort_keys=True) for step in steps}
    assert len(outputs) > len(SCRIPT) // 3, outputs
    assert all(step["metrics"]["values"] for step in steps)
    machines = [node for node, kind in spec["declaration"]["nodes"].items() if kind == "proc-state-machine"]
    histories = [node for node, kind in spec["declaration"]["nodes"].items() if kind == "proc-history"]
    assert histories and len(machines) == (0 if kind == "policy" else len(spec["controllers"]))
    assert steps[RESET_AT - 1]["nodes"][histories[0]] != steps[0]["nodes"][histories[0]]
    if machines:
        assert len({json.dumps(step["nodes"][machines[0]]) for step in steps}) > 2
        assert any(step["events"] for step in steps)
    if kind == "policy":
        assert "model-onnx" in spec["declaration"]["nodes"].values()
        assert [step["metrics"]["calls"] for step in steps] == [1] * len(SCRIPT)
    for node in machines + histories:
        assert steps[RESET_AT]["nodes"][node] == steps[0]["nodes"][node], node

    found = compare.compare_trace(web, native, 1e-6)
    assert found is None, divergence(found, web, native)


def test_a_web_controller_that_drifted_is_located(example):
    """The comparison names an end that computes something else: here the web plan's PD
    gains are twice the native ones from the first step on."""
    kind, folder, scene, native, spec = example
    engine = checkout()
    plans = spec["plan"]["controllers"] if "controllers" in spec["plan"] else [spec["plan"]]
    pd_nodes, gains = [], []
    for index, (plan, robot) in enumerate(zip(plans, spec["controllers"])):
        pd = next(node for node in plan["nodes"] if node["id"] == plan["output"]["pdNodeId"])
        doubled = [2 * gain for gain in native["steps"][0]["output"][robot]["substepPd"]["kps"]]
        pd["data"] = dict(pd["data"], kps=doubled)
        gains += [f"output.{robot}.substepPd.kps[{i}]" for i in range(len(doubled))]
        pd_nodes.append(f"controller-{index + 1}:{pd['id']}" if len(plans) > 1 else pd["id"])
    web = web_trace(engine, spec, folder.parent)

    found = compare.compare_trace(web, native, 1e-6)
    assert found is not None and found["category"] == compare.REGRESSION, found
    assert found["step"] == 0
    # The PD node's torque is the first thing that differs — or, where it saturates alike,
    # the gains the action carries.
    assert (any(found["field"].startswith(f"nodes.{node}.outputs") for node in pd_nodes)
            or found["field"] in gains), found


def test_a_web_page_that_loaded_another_model_is_located(tmp_path):
    """The policy's model file swapped on the web end: a divergence at the model node, from
    the first step whose input the two models disagree on (here the third: the arm starts
    at rest, and identity and negation agree on zero)."""
    engine = checkout()
    folder, scene, native, spec = capture("policy", tmp_path)
    [model] = spec["models"]
    model["path"] = str(ASSETS / "negate.onnx")
    web = web_trace(engine, spec, folder.parent)

    found = compare.compare_trace(web, native, 1e-6)
    value = native["steps"][2]["nodes"]["policy"]["outputs"][0][0]
    # The web recording is the comparison's reference: what it computed is "expected".
    assert found == dict(category=compare.REGRESSION, step=2, field="nodes.policy.outputs[0][0]",
                         expected=-value, actual=value), found


def divergence(found, web, native) -> str:
    """The first divergence with both ends' values — for the local run only: a report
    published from it keeps the category and the step (``compare_runtime.py``)."""
    step = found.get("step")
    detail = {key: found[key] for key in ("category", "field", "expected", "actual") if key in found}
    lines = [f"step {step}: {detail}" if step is not None else f"the run: {detail}"]
    if step is not None:
        for side, trace in (("web", web), ("native", native)):
            value = at(trace["steps"][step], found["field"])
            lines.append(f"{side}: {value!r}")
    lines.append(
        "reproduce: python -m scripts.compare_runtime trace --web <web.json> "
        "--native <native.json> --private"
    )
    return "\n".join(lines)


def at(value, path: str):
    """The value a ``difference`` path names. Keys may hold dots themselves (``robot.xml``)."""
    tokens = re.findall(r"[^.\[\]]+|\[\d+\]", path)
    while tokens:
        if tokens == ["length"]:
            return len(value) if isinstance(value, (list, dict)) else None
        if tokens[0].startswith("["):
            if not isinstance(value, list):
                return None
            index = int(tokens.pop(0)[1:-1])
            if index >= len(value):
                return None
            value = value[index]
            continue
        if not isinstance(value, dict):
            return None
        names = [index for index, token in enumerate(tokens) if not token.startswith("[")]
        for size in range(len(names), 0, -1):  # the longest key first: a dotted key wins its tail back
            if ".".join(tokens[:size]) in value:
                value = value[".".join(tokens[:size])]
                del tokens[:size]
                break
        else:
            return None
    return value


def test_hil_replays_policy_through_pause_and_reset(tmp_path):
    """Use the same physics on all three paths, including the HIL receipt clock."""
    from omo.host import STANDBY, ControlHost
    from omo.remote import RemoteAdapter
    from tests.omo.test_web_clock import Browser

    folder, scene, native, spec = capture("policy", tmp_path)
    web = web_trace(checkout(), spec, tmp_path)
    assert compare.compare_trace(web, native, 1e-6) is None

    class RecordedPage(Browser):
        def heartbeat(self):
            i = self.state.sequence
            if i < len(self.segment):
                step = self.segment[i]
                height = self.reference[i]["metrics"]["values"]["height"]
                self.state = replace(self.state, sensors={"base-height": (np.asarray(height, "<f4").tobytes(),)})
                self.state = replace(self.state, stamp=step["time"], qpos=tuple(step["qpos"]),
                                     qvel=tuple(step["qvel"]), controls=({"type": "keys", "pressed": step["keys"]},))
            super().heartbeat()

    with closing(CompiledProject(folder)) as model:
        page = RecordedPage(model)
        page.segment = scene[:RESET_AT]
        page.reference = web["steps"][:RESET_AT]
        with ControlHost(folder, adapter=RemoteAdapter(page.bus, timeout_s=.15)) as host:
            for start, end in ((0, RESET_AT), (RESET_AT, len(scene))):
                page.segment = scene[start:end]
                page.reference = web["steps"][start:end]
                if start:
                    host.reset()
                page.step_delay = .2
                page.pause_for(len(page.segment) * .2 + .1)
                result = host.run(len(page.segment) * PERIOD)
                assert result.state == STANDBY and result.stop_confirmed, result
                assert result.steps == result.accepted == len(page.frames) == end
                assert result.seconds == pytest.approx(len(page.segment) * PERIOD)
                frames = page.frames[start:end]
                assert [f.sequence for _, f, _ in frames] == list(range(1, len(page.segment) + 1))
                for (_, frame, _), step in zip(frames, web["steps"][start:end]):
                    expected, = step["output"].values()
                    assert frame.output["substepPd"]["target"] == pytest.approx(
                        expected["substepPd"]["target"], abs=1e-6, rel=0)
