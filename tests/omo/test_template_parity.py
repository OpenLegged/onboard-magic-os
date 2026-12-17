"""Replay the official BotLab templates through the web HIL protocol.

The template catalog is discovered the same way as vite-plugin-template-manifests.ts.
Use the BotLab Node version and BOTLAB_CHECKOUT=/path/to/BotLab or a sibling checkout. Jobs with both
repositories can set BOTLAB_REQUIRE_ENGINE_REPO=1 to forbid missing templates.

The reference owns MuJoCo and runs the shipped ONNX models. It records the
observations at each boundary, so the second controller receives exactly the
same inputs even for cameras and objects owned by the scene. The comparison
covers controller execution, the TypeScript PD processor and serialization.
Rendering needs a browser test.
"""

from __future__ import annotations

import json
import os
import random
import shutil
import subprocess
from contextlib import closing
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest
from botlab._compat import zip

from botlab import open_headless
from omo import transport
from omo.botlab_project import CompiledProject
from omo.contract import ACTIVE, IDLE, AdapterInfo, Gate, InputStatus, RobotState, check_frame

ROOT = Path(__file__).resolve().parents[2]
CHECKOUT = os.environ.get("BOTLAB_CHECKOUT") or os.environ.get("BOTLAB_ENGINE_REPO")
BOTLAB = (Path(CHECKOUT) if CHECKOUT else ROOT.parent / "BotLab").resolve()
TEMPLATES = BOTLAB / "public/templates"
EXAMPLES = sorted(p.parent.name for p in TEMPLATES.glob("*/manifest.json"))


def _scene_inputs(run, patch):
    """Supply the scene channels that the standalone robot model lacks."""
    import mujoco
    import numpy as np

    from botlab._runtime import _observations

    fill = _observations.fill_observation
    scenes = []
    for item in run.manifest["resources"]:
        if item["kind"] == "scene" and item["source"].endswith(".xml"):
            model = mujoco.MjModel.from_xml_path(str(run.directory / item["source"]))
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            scenes.append((model, data))

    def observe(binding, context):
        config = binding["data"]
        query = config.get("query", "")
        model, data = context["model"], context["data"]
        if binding["type"] == "obs-camera":
            # CI has no GL context. Use a changing, finite depth image with
            # the policy's actual resolution, and a fresh age slot if present.
            slots = binding["processor"].output_buffers
            images = [np.linspace(0.1, 0.9, len(slot), dtype=np.float32) for slot in slots]
            images[0] = np.roll(images[0], round(data.time * run.control_hz))
            if config.get("includeAgeSteps"):
                images[-1].fill(0)
            context = {**context, "camera_frames": lambda _: images}
        elif query == "body.contact":
            touching = np.zeros(model.nbody, dtype=np.float32)
            touching[model.geom_bodyid[data.contact.geom]] = 1
            context = {**context, "snapshot": {"contact_body": touching}}
        elif query.startswith("body.") and config.get("target"):
            # The browser resolves scene bodies in the merged world.
            target = config["target"]
            for scene, sample in scenes:
                if mujoco.mj_name2id(scene, mujoco.mjtObj.mjOBJ_BODY, target) > 0:
                    context = {**context, "model": scene, "data": sample}
                    break
        fill(binding, context)

    patch.setattr(_observations, "fill_observation", observe)


def _reference(directory, patch):
    from botlab._runtime import _command_input

    with open_headless(directory) as run:
        # Headless has no scene module; the controller's scene events are
        # still recorded on ControllerOutput and compared below.
        run.session.register_scene_event_receiver(lambda event: None)
        _scene_inputs(run, patch)
        run.reset()
        parameters = {k: v["default"] for k, v in run.manifest["parameters"].items()}
        sample = run.session._sample_native
        reset = run.physics.request_reset
        generation, sequence = 1, 0

        def capture(last_action, parameters_reader):
            data = sample(last_action, parameters_reader)
            state = RobotState(
                "sim", generation, sequence, data.time, ACTIVE if sequence else IDLE,
                (), (InputStatus("simulation", True),),
                qpos=tuple(data.qpos), qvel=tuple(data.qvel), session="test" if sequence else None,
                controls=({"type": "keys", "pressed": keys},), parameters=parameters.copy() or None,
            )
            fields = {k: tuple(getattr(data, k).ravel()) for k in run.session.controller_fields()}
            slots = {
                b["nodeId"]: tuple(v.astype("<f4").tobytes() for v in b["processor"].output_buffers)
                for b in run.session.observation_bindings()
            }
            samples.append((state, fields, slots))
            return data

        def capture_reset(reason, spec):
            nonlocal generation, sequence
            resets.append((reason, spec))
            generation, sequence = generation + 1, 0
            return reset(reason, spec)

        patch.setattr(run.session, "_sample_native", capture)
        patch.setattr(run.physics, "request_reset", capture_reset)
        for i, keys in enumerate(([], ["KeyW"], ["KeyW"], [], [], [])):
            samples, resets = [], []
            _command_input.set_pressed_keys(keys)
            if i == 3:
                for name, spec in run.manifest["parameters"].items():
                    options = [o["value"] for o in spec.get("options", []) if o["value"] != spec["default"]]
                    if options:
                        run.set_parameter(name, options[0])
                        parameters[name] = options[0]
            step = run.step()
            expected = deepcopy(run.last_output)  # PD buffers are live views.
            yield samples, resets, step, expected
            sequence += 1
            if run.completed:
                break


def _replay(project, info, sub, samples, resets, messages):
    def next_sample():
        state, fields, slots = samples.pop(0)
        sensors = {node["id"]: slots[node["id"]] for node in sub.get("sensors", ())}
        sample = replace(state, sensors=sensors or None,
                         sim_data={name: fields[name] for name in sub["fields"]} or None)
        encoded = transport.encode_state(sample)
        messages.append(("state", encoded))
        return transport.decode_state(encoded)

    state = next_sample()

    def reset(reason, spec):
        nonlocal state
        assert resets.pop(0) == (reason, spec)
        request = project.web_subscription()
        assert request == sub
        if spec:
            request["motionReset"] = spec
        message = transport.encode_reset(state.generation, project=request)
        assert transport.decode_web_reset(message) == (state.generation, request)
        messages.append(("reset", message))
        state = next_sample()
        return state

    result = project.compute(state, simulation=True, reset=reset)
    assert not resets and not samples
    frame = project.output.frame(state, result, session="test", sequence=state.sequence + 1,
                                 validity_s=info.control_period)
    telemetry = {**project.telemetry(), "compute_ms": 1, "receipt_ms": None}
    message = transport.encode_frame(frame, telemetry=telemetry)
    messages.append(("command", message))
    wire, display = transport.decode_web_command(message)
    gate = Gate("sim", state.generation, info.modes, {}, "test", state.sequence, info.dimensions)
    assert check_frame(wire, gate, now=state.stamp) is None
    assert not wire.targets
    return wire.output, display, result


def _record_pd(patch):
    """Compare each PD node with BotLab's own independent TypeScript implementation."""
    from botlab._runtime._processors._pd import PDProcessor

    from botlab import PD_COLUMNS

    nodes = {}
    init, reset, compute = PDProcessor.init, PDProcessor.reset, PDProcessor.compute

    def start(node, config, dims):
        init(node, config, dims)
        nodes[node] = {"config": config, "dims": dims, "steps": []}

    def clear(node):
        reset(node)
        nodes[node]["steps"].append(None)

    def evaluate(node, inputs):
        compute(node, inputs)
        pd = node.get_substep_pd()
        nodes[node]["steps"].append({
            "inputs": [v.tolist() if v is not None else None for v in inputs],
            "output": node.output_buffers[0].tolist(),
            "pd": {key: pd[name].tolist() for key, name in PD_COLUMNS.items() if name in pd} if pd else None,
        })

    patch.setattr(PDProcessor, "init", start)
    patch.setattr(PDProcessor, "reset", clear)
    patch.setattr(PDProcessor, "compute", evaluate)
    return nodes.values()


def _check_web_protocol(info, messages, pd_nodes):
    """Have BotLab consume each output and send its own sensor stream back."""
    controller = BOTLAB / "src/domain/hil/omoController.ts"
    if not controller.is_file():
        message = f"BotLab checkout has no OMO browser controller at {controller}"
        if os.environ.get("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
            pytest.fail(message)
        pytest.skip(message)
    result = subprocess.run(
        ["node", Path(__file__).with_name("template_replay.mjs"), BOTLAB / "src/domain/hil"],
        input=json.dumps({"info": json.loads(transport.encode_info(info)), "messages": messages,
                          "pdNodes": list(pd_nodes)}),
        text=True, stdout=subprocess.PIPE, timeout=30, check=True,
    )
    inputs = (text for topic, text in messages if topic == "state")
    previous = None
    for reference, web in zip(inputs, json.loads(result.stdout), strict=True):
        previous = transport.decode_state(web, previous=previous)
        assert previous == transport.decode_state(reference)


@pytest.mark.skipif(not EXAMPLES, reason="BotLab template checkout unavailable")
def test_template_sdk_matches_web_sources():
    """Detect additions to the public SDK even before a template uses them."""
    from omo.plan_contract import SDK_REVISION

    web = BOTLAB / "src/domain/python/botlab"
    if (BOTLAB / ".git").exists():
        import subprocess

        locked = subprocess.check_output(
            ["git", "ls-files", "--stage", "vendor/botlab-python"], cwd=BOTLAB, text=True,
        )
        assert locked.split()[1] == SDK_REVISION, "BotLab pins another SDK revision"
    from botlab import sdk
    embedded = Path(sdk.__file__).resolve().parent
    names = {p.name for folder in (web, embedded) for p in folder.glob("*.py")}
    changed = sorted(name for name in names if not (web / name).is_file()
                     or not (embedded / name).is_file()
                     or (web / name).read_bytes() != (embedded / name).read_bytes())
    assert not changed, f"Check the pinned botlab-python SDK: {changed}"


@pytest.fixture(params=EXAMPLES or [None])
def template(request, tmp_path):
    example = request.param
    if example is None:
        message = f"No template manifests under {TEMPLATES}. Set BOTLAB_CHECKOUT."
        if CHECKOUT or TEMPLATES.exists() or os.environ.get("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
            pytest.fail(message)
        pytest.skip(message)
    source = TEMPLATES / example
    manifest = json.loads((source / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["id"] == example
    required = ["main.py", "controller.py", *(a["path"] for a in manifest["assets"])]
    missing = [name for name in required if not (source / name).exists()]
    assert not missing, f"{example}: missing template files {missing}"
    # Some examples exceed 100 MiB. Keep only one unpacked project at a time.
    with TemporaryDirectory(dir=tmp_path) as folder:
        yield shutil.copytree(source, Path(folder) / example, ignore=shutil.ignore_patterns("__pycache__"))


@pytest.fixture
def input_state():
    from botlab import command_input

    previous = command_input.set_input_snapshot(())
    rng = random.getstate()
    try:
        yield
    finally:
        command_input.restore_input_snapshot(previous)
        command_input.reset_input_state()
        random.setstate(rng)


def test_template_web_hil_matches_native(template, input_state, monkeypatch):
    import numpy as np

    # The runtime owns global SDK bindings. Close the first session and
    # remove all scene fixtures before opening the independent HIL session.
    random.seed(0)
    with monkeypatch.context() as patch:
        trace = list(_reference(template, patch))
    random.seed(0)
    pd_nodes = _record_pd(monkeypatch)
    with closing(CompiledProject(template)) as project:
        model = project.physics.model
        info = AdapterInfo.browser(nq=model.nq, nv=model.nv, nu=model.nu,
                                   control_period=1 / project.control_hz, timestep=model.opt.timestep)
        project.prepare(transport.decode_info(transport.encode_info(info)))
        project.reset(reset_physics=False)
        sub = project.web_subscription()
        initial = transport.encode_reset(0, project=sub)
        messages = [("reset", initial)]
        assert transport.decode_web_reset(initial) == (0, sub)
        for i, (samples, resets, record, expected) in enumerate(trace):
            output, display, result = _replay(project, info, sub, samples, resets, messages)
            assert vars(result.frame) == vars(record.frame)
            assert result.completed == expected.completed
            assert output == expected.action_buffers(), f"{template.name} step {i}"
            np.testing.assert_equal(project.action, expected.action)
            np.testing.assert_equal(result.control, expected.control)
            np.testing.assert_equal(result.substep_pd, expected.substep_pd)
            assert display["metrics"] == expected.metrics
            assert display["readback"] == expected.readback
            assert display.get("claimedKeys", []) == expected.claimed_keys
            assert display.get("decisions", []) == expected.decisions
            assert display.get("sceneEvents", []) == expected.scene_events
            assert display["calls"] == expected.calls
            assert display["inference_ms"] == result.inference_ms >= 0
        assert project.physics.data.time == 0
    _check_web_protocol(info, messages, pd_nodes)
