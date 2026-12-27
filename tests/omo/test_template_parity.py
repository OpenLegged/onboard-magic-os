"""Replay the official BotLab templates through the web HIL protocol.

The template catalog is discovered the same way as vite-plugin-template-manifests.ts.
Use the BotLab Node version and BOTLAB_CHECKOUT=/path/to/BotLab or a sibling checkout. Jobs with both
repositories can set BOTLAB_REQUIRE_ENGINE_REPO=1 to forbid missing templates.

The reference owns MuJoCo and runs the shipped ONNX models. It records the
observations at each boundary, so the second controller receives exactly
the same inputs even for cameras and objects owned by the scene. The comparison
covers controller execution, the TypeScript PD processor and serialization.
Rendering needs a browser test.

The page's wire (OMOB v1) carries the robot's coordinates as float32 and a
camera's depth as 16 bits. The reference is the page: it snaps the robot to
float32 before its controller reads it, and shows images the page can send, so
that what crosses the wire is exactly what both controllers compute on.
"""

from __future__ import annotations

import base64
import io
import itertools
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

import numpy as np
import pytest
from botlab import open_headless

from omo import transport
from omo.botlab_project import CompiledProject
from omo.bus import COMMAND, RESET, STATE
from omo.contract import (
    ACTIVE,
    IDLE,
    AdapterInfo,
    Gate,
    InputStatus,
    Receipt,
    RobotState,
    check_frame,
)
from omo.wire import omob

ROOT = Path(__file__).resolve().parents[2]
CHECKOUT = os.environ.get("BOTLAB_CHECKOUT") or os.environ.get("BOTLAB_ENGINE_REPO")
BOTLAB = (Path(CHECKOUT) if CHECKOUT else ROOT.parent / "BotLab").resolve()
TEMPLATES = BOTLAB / "public/templates"
EXAMPLES = sorted(p.parent.name for p in TEMPLATES.glob("*/manifest.json"))


def jpeg(pixels) -> bytes:
    """A camera's RGB as the page puts it on the wire: u8 pixels, JPEG-encoded."""
    from PIL import Image

    out = io.BytesIO()
    Image.fromarray(np.asarray(pixels, dtype=np.uint8).reshape(*pixels.shape, 3)).save(out, "JPEG", quality=92)
    return out.getvalue()


def _camera(binding, step: int):
    """What a camera shows at a step, without a renderer: the slots the
    controller reads, and the frames the page sends for them — a depth image
    as 16 bits, an RGB image as JPEG — which decode to exactly those slots."""
    from botlab._runtime._observations._camera_config import (
        CAMERA_MODE_CHANNELS,
        camera_channel_sizes,
        camera_frame_size,
        camera_output_mode,
    )
    from PIL import Image

    data = binding["data"]
    width, height = camera_frame_size(data)
    buffers = [np.asarray(buffer, dtype="<f4") for buffer in binding["processor"].output_buffers]
    assert [buffer.size for buffer in buffers] == camera_channel_sizes(data)
    slots, images = [], []
    channels = CAMERA_MODE_CHANNELS[camera_output_mode(data)]
    for channel, buffer in zip(channels, buffers):
        # A changing, finite image with the policy's actual resolution.
        line = np.linspace(0.1, 0.9, buffer.size)
        if channel == "rgb":
            frame = jpeg(np.roll(line.reshape(height, width, 3) * 255, 3 * step, axis=1).astype(np.uint8))
            with Image.open(io.BytesIO(frame)) as image:
                pixels = np.asarray(image.convert("RGB"))
            slots.append(pixels.astype("<f4").ravel() / np.float32(255))
            images.append((1, "jpeg", frame))
        elif channel == "depth":
            counts = np.rint(np.roll(line, step) * 65535).astype("<u2")
            slots.append(counts.astype("<f4") / np.float32(65535))
            images.append((2, "depth16", counts))
        else:
            values = np.roll(line, step).astype("<f4")
            slots.append(values)
            images.append((3 if channel == "semantic" else 4, "float", values))
    rest = buffers[len(channels):]
    if data.get("includeAgeSteps"):
        slots.append(rest.pop(0))  # a fresh frame
        age = int(slots[-1][0])
    else:
        age = None
    if data.get("includeGimbalAngles"):
        slots.append(rest.pop(0))
        angles = (float(slots[-1][0]), float(slots[-1][1]))
    else:
        angles = None
    assert not rest
    return slots, {"images": images, "age": age, "angles": angles}


def _scene_inputs(run, patch, shown=None):
    """Supply the scene channels that the standalone robot model lacks, and —
    given a mapping — keep what each camera sent for the wire."""
    import mujoco

    shown = {} if shown is None else shown
    from botlab._runtime import _observations, _observe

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
            # CI has no GL context.
            slots, sent = _camera(binding, round(data.time * run.control_hz))
            shown[binding["nodeId"]] = sent
            context = {**context, "camera_frames": lambda _: slots}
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
    # The SDK's native observation runner imports the fallback by name.
    patch.setattr(_observe, "fill_observation", observe)


def f32(value) -> float:
    """A number as the wire carries it."""
    return float(np.float32(value))


def as_the_board_reads(value) -> float:
    """A parameter after the wire: the board takes the shortest float32 spelling, the slider's."""
    return float(str(np.float32(value)))


def _reference(directory, patch):
    from botlab._runtime import _command_input

    with open_headless(directory) as run:
        # Headless has no scene module; the controller's scene events are
        # still recorded on ControllerOutput and compared below.
        # Check every slot, including all four robots in the multiplayer
        # template. Derived bounds must not opt a policy into extra guards.
        for resource in run.manifest["resources"]:
            if resource["kind"] != "robot":
                continue
            resolved = run.session.preset_resolution(resource["id"])
            values = resolved.effective
            if values["actionDimension"] == 0:
                continue
            names = values["jointNames"]
            assert len(set(names)) == len(names) == values["actionDimension"]
            for field in ("position", "effort"):
                assert list(values["limits"][field]) == names
                if resolved.sources["limits." + field] != "preset":
                    assert field not in resolved.config.get("limits", {}) or (
                        field == "position" and values["limitPdTargetToJointRange"]
                    )
            if directory.name in ("g1-gmtrack", "microduck"):
                assert resolved.sources["limits.effort"] == "mjcf"
            if directory.name == "beni-jump":
                assert all(values["limits"]["position"][wheel] is None for wheel in ("LW", "RW"))
        run.session.register_scene_event_receiver(lambda event: None)
        shown = {}
        _scene_inputs(run, patch, shown)
        run.reset()
        parameters = {k: as_the_board_reads(v["default"]) for k, v in run.manifest["parameters"].items()}
        for name, value in parameters.items():
            run.set_parameter(name, value)
        sample = run.session._sample_native
        reset = run.physics.request_reset
        generation, sequence = 1, 0

        def capture(last_action, parameters_reader):
            # The page shows float32: the robot is snapped to where it says it
            # is, so that the controller reads here what crosses the wire there.
            data = run.physics.data
            data.qpos[:] = data.qpos.astype("<f4")
            data.qvel[:] = data.qvel.astype("<f4")
            sample(last_action, parameters_reader)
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
            samples.append((state, fields, slots, dict(shown)))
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
                        run.set_parameter(name, as_the_board_reads(options[0]))
                        parameters[name] = as_the_board_reads(options[0])
            step = run.step()
            expected = deepcopy(run.last_output)  # PD buffers are live views.
            yield samples, resets, step, expected
            sequence += 1
            if run.completed:
                break


def _b64(raw) -> str:
    return base64.b64encode(raw).decode("ascii")


def _reading(state, fields, slots, cameras, subscription, count):
    """What the page shows for a reference sample, twice over: the state OMO's
    own page link writes, and the scene the BotLab page is told to show."""
    wire, scene = {}, {}
    for node in subscription.get("sensors", ()):
        name = node["id"]
        if name not in cameras:
            wire[name] = tuple(slots[name])
            scene[name] = [
                {"kind": "float", "dims": [len(raw) // 4], "data": _b64(raw), "sample_seq": next(count)}
                for raw in slots[name]
            ]
            continue
        sent = cameras[name]
        wire[name], scene[name] = [], []
        last = len(sent["images"]) - 1
        for index, (channel, kind, data) in enumerate(sent["images"]):
            entry = {"kind": kind, "channel": channel, "width": node["data"]["width"],
                     "height": node["data"]["height"]}
            shown = {**entry, "sample_seq": next(count)}
            if kind == "jpeg":
                shown["data"] = _b64(data)
            elif kind == "depth16":
                shown["data"] = [int(value) for value in data]
            else:
                entry["dims"] = shown["dims"] = [entry["height"], entry["width"]]
                shown["data"] = _b64(np.ascontiguousarray(data, dtype="<f4").tobytes())
            if index == last:
                if sent["age"] is not None:
                    entry["age_steps"] = shown["age"] = sent["age"]
                if sent["angles"] is not None:
                    entry["gimbal"] = {"pan": sent["angles"][0], "tilt": sent["angles"][1]}
                    shown["gimbal"] = entry["gimbal"]
            wire[name].append({**entry, "data": data})
            scene[name].append(shown)
    sim_data = {name: fields[name] for name in subscription["fields"]}
    return (
        replace(state, sensors=wire or None, sim_data=sim_data or None),
        {
            "time": state.stamp, "qpos": list(state.qpos), "qvel": list(state.qvel),
            "controls": list(state.controls), "parameters": state.parameters,
            "sim_data": {name: list(values) for name, values in sim_data.items()} or None,
            "sensors": scene or None,
        },
    )


class Wire:
    """The page's link and the host's, joined in one process: what either
    writes the other reads, for as long as the run needs."""

    def __init__(self):
        self.page, self.host = omob.OmobLink(omob.load()), omob.OmobLink(omob.load())

    def sent(self, topic, message):
        """The page publishes: the frames, and what the host read of them."""
        frames, arrived = [], []
        for frame in self.page.encode(topic, message):
            frames.append(frame)
            self.host.receive(bytearray(frame), arrived)
        return frames, [payload for kind, payload, _ in arrived if kind == topic]

    def answered(self, topic, message):
        """The host publishes: the frames, and what the page read of them."""
        frames, arrived = [], []
        for frame in self.host.encode(topic, message):
            frames.append(frame)
            self.page.receive(bytearray(frame), arrived)
        return frames, [payload for kind, payload, _ in arrived if kind == topic]


class Run:
    """One replay through the wire: what the host published, what the page
    answered, and what the page showed for each — kept for BotLab's own page
    to read back."""

    def __init__(self, project, info, subscription, wire, events):
        self.project, self.info, self.subscription, self.wire, self.events = (
            project, info, subscription, wire, events)
        self.pending, self.answered, self.expect = [], [], {}
        self.described = False  # a reset restarts the robot: it describes itself before its state
        self.count = itertools.count(1)  # every sensor sample is news once
        self.samples, self.resets = [], []

    def start(self):
        """The run opens as a managed host opens it: a reset into generation 1."""
        frames, [text] = self.wire.answered(RESET, transport.encode_reset(0, project=self.subscription))
        assert transport.decode_web_reset(text) == (0, self.subscription)
        self.pending, self.expect = frames, {"project": self.subscription}
        self.described = True

    def show(self):
        """The page shows its next sample; the host reads it as it was sent."""
        state, fields, slots, cameras = self.samples.pop(0)
        shown, scene = _reading(state, fields, slots, cameras, self.subscription, self.count)
        _, [decoded] = self.wire.sent(STATE, shown)
        # What the controller reads here is what it read in the reference, sensors and all.
        assert replace(decoded, sensors=None) == replace(shown, sensors=None)
        assert (decoded.sensors or {}) == {node["id"]: slots[node["id"]] for node in self.subscription.get("sensors", ())}
        self.events.append({
            "host": [_b64(frame) for frame in self.pending], "sample": scene, "expect": self.expect,
            "topics": ["info"] * self.described + ["receipt"] * len(self.answered) + [STATE],
            "receipts": self.answered,
            "state": decoded,
        })
        self.pending, self.answered, self.expect, self.described = [], [], {}, False
        return decoded

    def step(self, samples, resets):
        self.samples, self.resets = list(samples), list(resets)

        def reset(reason, spec):
            nonlocal state
            assert self.resets.pop(0) == (reason, spec)
            request = self.project.web_subscription()
            assert request == self.subscription
            if spec:
                request["motionReset"] = spec
            frames, [text] = self.wire.answered(
                RESET, transport.encode_reset(state.generation, project=request))
            assert transport.decode_web_reset(text) == (state.generation, request)
            self.pending.extend(frames)
            self.expect, self.described = {"project": request}, True
            state = self.show()
            return state

        state = self.show()
        result = self.project.compute(state, simulation=True, reset=reset)
        assert not self.resets and not self.samples
        frame = self.project.output.frame(state, result, session="test", sequence=state.sequence + 1,
                                          validity_s=self.info.control_period)
        telemetry = {**self.project.telemetry(), "compute_ms": 1, "receipt_ms": None}
        frames, [text] = self.wire.answered(COMMAND, transport.encode_frame(frame, telemetry=telemetry))
        wire_frame, display = transport.decode_web_command(text)
        gate = Gate("sim", state.generation, self.info.modes, {}, "test", state.sequence, self.info.dimensions)
        assert check_frame(wire_frame, gate, now=state.stamp) is None
        assert not wire_frame.targets
        self.pending.extend(frames)
        self.answered.append(Receipt(True, frame.sequence, None, state.stamp, "sim", state.generation,
                                     "test", frame.kind))
        self.expect = {"output": wire_frame.output, "telemetry": display}
        return wire_frame.output, display, result

    def finish(self):
        """The page reads the last command too; the trace has no state after it."""
        self.events.append({
            "host": [_b64(frame) for frame in self.pending], "sample": None, "expect": self.expect,
            "topics": ["receipt"], "receipts": self.answered, "state": None,
        })
        self.pending, self.answered = [], []


def _record_pd(patch):
    """Compare each PD node with BotLab's own independent TypeScript implementation."""
    from botlab import PD_COLUMNS
    from botlab._runtime._processors._pd import PDProcessor

    pd_columns = {**PD_COLUMNS, "tauFf": "tau_ff"}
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
            "pd": {key: pd[name].tolist() for key, name in pd_columns.items() if name in pd} if pd else None,
        })

    patch.setattr(PDProcessor, "init", start)
    patch.setattr(PDProcessor, "reset", clear)
    patch.setattr(PDProcessor, "compute", evaluate)
    return nodes.values()


def _check_web_protocol(info, events, pd_nodes):
    """Have BotLab consume each frame the host sent, and send its own for each state."""
    controller = BOTLAB / "src/domain/hil/omoController.ts"
    if not controller.is_file():
        message = f"BotLab checkout has no OMO browser controller at {controller}"
        if os.environ.get("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
            pytest.fail(message)
        pytest.skip(message)
    result = subprocess.run(
        ["node", Path(__file__).with_name("template_replay.mjs"), BOTLAB / "src/domain/hil"],
        input=json.dumps({"info": json.loads(transport.encode_info(info)), "pdNodes": list(pd_nodes),
                          "events": [{key: event[key] for key in ("host", "sample", "expect")}
                                     for event in events]}),
        text=True, stdout=subprocess.PIPE, timeout=180, check=True,
    )
    published = json.loads(result.stdout)
    assert len(published) == len(events)
    link = omob.OmobLink(omob.load())
    for index, (event, mine) in enumerate(zip(events, published)):
        arrived = []
        # The host's frames go by first, as they did on the wire: a reset is what names the parameters.
        for frame in event["host"]:
            link.receive(bytearray(base64.b64decode(frame)), arrived)
        arrived.clear()
        for frame in mine["frames"]:
            link.receive(bytearray(base64.b64decode(frame)), arrived)
        # The page published what OMO's own page link published for the same state, sensors and all,
        # and answered each command as the host's own page does.
        assert [kind for kind, _, _ in arrived] == event["topics"], index
        states = [payload for kind, payload, _ in arrived if kind == "state"]
        receipts = [payload for kind, payload, _ in arrived if kind == "receipt"]
        assert states == [event["state"]] * len(states), index
        assert receipts == event["receipts"], index


@pytest.mark.skipif(not EXAMPLES, reason="BotLab template checkout unavailable")
def test_template_sdk_matches_web_sources():
    """Detect additions to the public SDK even before a template uses them."""
    from omo.plan_contract import SDK_REVISION

    web = BOTLAB / "src/domain/python/botlab"
    if (BOTLAB / ".git").exists():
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
    missing = [name for name in required if not (source / name).is_file()]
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


def as_the_page_delivers(output: dict) -> dict:
    """The host's output as the page receives it: the wire carries float32."""
    delivered = {}
    if "ctrl" in output:
        delivered["ctrl"] = [f32(value) for value in output["ctrl"]]
    if "substepPd" in output:
        delivered["substepPd"] = {
            name: values if name.endswith("Indices") else [f32(value) for value in values]
            for name, values in output["substepPd"].items()
        }
    return delivered


def test_template_web_hil_matches_native(template, input_state, monkeypatch):
    if omob.load() is None:  # a broken pin or install, never a reason to skip (see test_omob_wire.py)
        pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}")
    pytest.importorskip("PIL.Image")

    # The runtime owns global SDK bindings. Close the first session and
    # remove all scene fixtures before opening the independent HIL session.
    random.seed(0)
    with monkeypatch.context() as patch:
        trace = list(_reference(template, patch))
    random.seed(0)
    pd_nodes = _record_pd(monkeypatch)
    events = []
    with closing(CompiledProject(template)) as project:
        model = project.physics.model
        info = AdapterInfo.browser(nq=model.nq, nv=model.nv, nu=model.nu,
                                   control_period=1 / project.control_hz, timestep=model.opt.timestep)
        project.prepare(transport.decode_info(transport.encode_info(info)))
        project.reset(reset_physics=False)
        run = Run(project, info, project.web_subscription(), Wire(), events)
        run.start()
        for i, (samples, resets, record, expected) in enumerate(trace):
            output, display, result = run.step(samples, resets)
            assert vars(result.frame) == vars(record.frame)
            assert result.completed == expected.completed
            assert output == as_the_page_delivers(expected.action_buffers()), f"{template.name} step {i}"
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
        run.finish()
        assert project.physics.data.time == 0
    _check_web_protocol(info, events, pd_nodes)
