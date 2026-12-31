"""BotLab's own page code, out of the BotLab checkout, over a socket to an OMO
service: the chain runs in lockstep, every command answered and every period
computed on the state the page showed for it.
"""

from __future__ import annotations

import base64
import contextlib
import io
import json
import os
import queue
import socket
import subprocess
import threading
from contextlib import closing
from pathlib import Path

import numpy as np
import pytest
from botlab.hil.wsstream import WebSocketStream

from omo.botlab_project import CompiledProject
from omo.host import STANDBY, ControlHost
from omo.manage import REPLY, REQUEST
from omo.remote import RemoteAdapter
from omo.ros import serve
from omo.sim import SimAdapter
from omo.web_sim import WebSimulation
from omo.wire import WireBus, omob
from tests.omo.conftest import write_arm_project
from tests.omo.gateway_support import (
    DEVICE,
    ORIGIN,
    TOKEN,
    browser_socket,
    open_pipe,
    session_socket,
)
from tests.omo.test_hil_subscription import CONTROLLER
from tests.omo.test_manage import deploy_as_the_page
from tests.omo.test_omob_chain import PERIOD, STEPS, read

if omob.load() is None:  # a broken pin or install, never a reason to skip (see test_omob_wire.py)
    pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}", pytrace=False)

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")
pytest.importorskip("PIL.Image")

HARNESS = Path(__file__).with_name("omob_page.mjs")


def checkout() -> Path:
    root = Path(__file__).parents[2]
    named = os.getenv("BOTLAB_CHECKOUT") or os.getenv("BOTLAB_ENGINE_REPO")
    engine = Path(named) if named else root.parent / "BotLab"
    if not (engine / "src/domain/hil/omoWireSim.ts").is_file():
        if named or os.getenv("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
            pytest.fail(f"BotLab checkout has no OMO wire simulation at {engine}")
        pytest.skip("set BOTLAB_CHECKOUT to run BotLab's own page against the service")
    return engine


@contextlib.contextmanager
def service(folder):
    """The service as `omo serve` stands it without a gateway: a listening bus
    for the page, the simulation endpoint behind it, and the host's wire."""
    page_side = WireBus()
    page_side.listen("127.0.0.1", 0)
    near, far = socket.socketpair()
    adapter, inside = WireBus(), WireBus()
    adapter.attach(near)
    inside.attach(far)
    WebSimulation(adapter, page_side, timeout=5.0)
    spinning = [threading.Thread(target=bus.spin_forever, daemon=True) for bus in (page_side, adapter)]
    for thread in spinning:
        thread.start()
    try:
        yield page_side.port, inside
    finally:
        for bus in (page_side, adapter):
            bus.close()


def what_the_page_shows(model) -> dict:
    """The scene the page is told to show: where the robot is, and what its
    sensors read at each step — the same readings as the Python page's."""
    from PIL import Image

    steps = []
    for step in range(STEPS + 1):
        pixels = np.asarray([[step * 20, 0, 255 - step * 20], [0, step * 10, 0]], dtype=np.uint8)
        out = io.BytesIO()
        Image.fromarray(pixels.reshape(1, 2, 3)).save(out, "JPEG", quality=92)
        depth = [(step * 8192) % 65536, 65535]
        steps.append({
            "rgb": base64.b64encode(out.getvalue()).decode("ascii"), "depth": depth,
            "age": step % 3, "scan": np.asarray([-1, -0.25 * step], dtype="<f4").tolist(),
        })
    sample = SimAdapter(model.physics.model, model.physics.data).snapshot()
    return {
        "period": PERIOD, "timestep": 0.005, "steps": STEPS, "time": 3.125,
        "nq": model.physics.model.nq, "nv": model.physics.model.nv, "nu": model.physics.model.nu,
        "qpos": list(sample.qpos), "qvel": list(sample.qvel), "readings": steps,
    }


def test_botlab_page_runs_the_chain_in_lockstep(tmp_path, monkeypatch):
    engine = checkout()
    folder = write_arm_project(tmp_path / "arm", controller=CONTROLLER)
    with closing(CompiledProject(folder)) as model:
        spec = tmp_path / "scene.json"
        spec.write_text(json.dumps(what_the_page_shows(model)))
        with service(folder) as (port, inside):
            page = subprocess.Popen(
                ["node", str(HARNESS), str(engine / "src/domain/hil"), str(port), str(spec)],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            )
            try:
                with ControlHost(folder, adapter=RemoteAdapter(inside, timeout_s=5.0)) as host:
                    computed = []
                    compute = host.project.compute

                    def record(state, **kwargs):
                        computed.append((state.sequence, state.sensors))
                        return compute(state, **kwargs)

                    monkeypatch.setattr(host.project, "compute", record)
                    summary = host.run(PERIOD * STEPS)
                out, err = page.communicate(timeout=60)
            finally:
                if page.poll() is None:
                    page.kill()
    assert page.returncode == 0, err[-2000:]
    report = json.loads(out)

    assert (summary.state, summary.steps, summary.accepted, summary.rejected) == (STANDBY, STEPS, STEPS, 0), report
    assert summary.stop_confirmed
    assert report["failures"] == []
    [subscription] = report["subscriptions"]
    nodes = {node["data"].get("outputMode", node["type"]): node["id"] for node in subscription["sensors"]}
    # Every period was computed on the state the page showed for it, its sensors included.
    assert [sequence for sequence, _ in computed] == list(range(STEPS))
    for sequence, sensors in computed:
        assert sensors == {nodes[kind]: slots for kind, slots in read(sequence).items()}
    # The page took each command, with the telemetry it announced, and answered every one.
    assert len(report["commands"]) == STEPS
    assert [receipt["sequence"] for receipt in report["receipts"] if receipt["kind"] == "control"] == list(range(1, STEPS + 1))
    assert all(receipt["accepted"] for receipt in report["receipts"])
    assert report["receipts"][-1]["kind"] == "stop"
    assert_display_rate(report["telemetry"][1:])


def assert_display_rate(entries):
    """Ten times a second, and with any step that computed past its period: no silent step was late."""
    every = round(1 / PERIOD / 10)
    assert all(entry is not None for entry in entries[::every])
    assert all(entry is None or entry["compute_ms"] > PERIOD * 1000
               for index, entry in enumerate(entries) if index % every)


PAIRED_HARNESS = Path(__file__).with_name("omob_paired_page.mjs")


PREVIEW = """from botlab import Controller, Robot, Sensor, project
project("Preview", control_hz=50, physics_hz=200, parameters={{"stage": {{"default": 0, "range": [0, 2]}}}})
robot = Robot("robot.xml", config={config!r})
front = Sensor(robot, name="front", config={{"outputMode": "rgbd", "width": 2, "height": 1}})

class Preview(Controller):
    def step(self, observation, frame):
        stage = self._sim.parameters.get("stage")
        front.preview_rgb(None if stage == 2 else [1. - stage, 0., stage, 0., 1., 0.])
        return [0., 0.]

def create_controller(sim):
    controller = Preview(robot)
    controller._sim = sim
    return controller
"""


@pytest.mark.parametrize("preview", [False, True])
def test_botlab_page_runs_a_deployed_project_through_the_paired_service(tmp_path, monkeypatch, preview):
    """BotLab's own page code against the paired service: the HIL handshake and pipe over the
    gateway, the page's scene described, the project started from the page — and the run's
    controller process taking the page link over, computing every period on the state the page
    showed for it, until its STOP."""
    engine = checkout()
    # Keep the camera and scan inputs in the paired run, with a real model call
    # whose telemetry must cross the same link as the command.
    policy = CONTROLLER.replace("import PolicyController", "import Model, PolicyController").replace(
        "front.rgb().at(4)", 'Model("identity.onnx")(front.rgb().at(4))',
    )
    folder = write_arm_project(tmp_path / "arm", controller=PREVIEW if preview else policy)
    if not preview:
        (folder / "identity.onnx").write_bytes((Path(__file__).parents[1] / "assets/identity.onnx").read_bytes())
    monkeypatch.setenv("PYTHONPATH", str(Path(serve.__file__).resolve().parents[2]))
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    started = queue.Queue()
    create = serve._gateway

    def capture(*args, **kwargs):
        server = create(*args, **kwargs)
        started.put(server)
        return server

    monkeypatch.setattr(serve, "_gateway", capture)
    service = threading.Thread(
        target=serve.run, args=(("127.0.0.1", 0), tmp_path / "store"),
        kwargs={"local": True, "device": DEVICE}, daemon=True,
    )
    service.start()
    server = started.get(timeout=5)
    url = f"ws://127.0.0.1:{server.socket.getsockname()[1]}"
    files = [(path.name, path.read_bytes()) for path in sorted(folder.iterdir())]
    try:
        with closing(CompiledProject(folder)) as model:
            spec = tmp_path / "scene.json"
            spec.write_text(json.dumps(dict(what_the_page_shows(model), preview=preview)))
            # The page's management, as the page's own device code does it: deploy over this link...
            with session_socket(url), browser_socket(url) as ws, closing(WireBus()) as page:
                open_pipe(ws)
                page.attach(WebSocketStream(ws))
                messages = {topic: [] for topic in (REPLY,)}
                page.subscribe(REPLY, messages[REPLY].append)
                ids = iter(range(1, 100))

                def ask(op, **params):
                    number = next(ids)
                    page.publish(REQUEST, json.dumps(dict(id=number, op=op, **params)))
                    from tests.omo.test_wire import spin_until
                    spin_until(page, lambda: messages[REPLY])
                    reply = json.loads(messages[REPLY].pop())
                    assert reply["id"] == number and reply["ok"], reply
                    return reply

                project = deploy_as_the_page(ask, files)
            # ... then the page itself, out of the BotLab checkout, starts the deployed project.
            page = subprocess.Popen(
                ["node", str(PAIRED_HARNESS), str(engine / "src"), f"{url}/device/{DEVICE}", ORIGIN, str(spec),
                 project["id"], project["current_build_id"]],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            )
            with session_socket(url):
                out, err = page.communicate(timeout=90)
    finally:
        server.shutdown()
        service.join(timeout=10)
        assert not service.is_alive()
    assert page.returncode == 0, (err[-2000:], out[-3000:])
    report = json.loads(out)
    assert report["failures"] == [], report
    [subscription] = report["subscriptions"]
    nodes = {node["data"].get("outputMode", node["type"]): node["id"] for node in subscription["sensors"]}
    record = json.loads((tmp_path / "store" / "runs" / "1.json").read_text())
    # The page stopped the run itself once the spec's steps were taken, and the host's STOP was taken.
    assert (record["state"], record["ended"], record["by"]) == ("ended", "stopped", "page"), record
    assert record["stop_confirmed"] is True, record
    taken = len(report["commands"])
    assert taken >= STEPS
    # The page took each command, with the telemetry it announced, and answered every one.
    assert [receipt["sequence"] for receipt in report["receipts"] if receipt["kind"] == "control"] == list(range(1, taken + 1))
    assert all(receipt["accepted"] for receipt in report["receipts"])
    assert report["receipts"][-1]["kind"] == "stop"
    if preview:
        assert report["preview"] == [[1, 0, 0, 0, 1, 0], [0, 0, 1, 0, 1, 0], None]
    else:
        entries = report["telemetry"][1:taken + 1]
        assert_display_rate(entries)
        assert any(entries)
        for entry in entries:
            if entry is not None:
                assert entry["calls"] == 1 and 0 < entry["inference_ms"] <= entry["compute_ms"], entry
    start = [reply for reply in report["replies"] if reply.get("id") == 1]
    assert start and start[0]["ok"] and start[0]["run"]["state"] == "running", report["replies"]
    stop = [reply for reply in report["replies"] if reply.get("id") == 2]
    assert stop and stop[0]["ok"] and stop[0]["run"]["ended"] == "stopped", report["replies"]
    assert [event["event"] for event in report["events"]] == ["run.ended"]
    assert report["events"][0]["run"]["stop_confirmed"] is True
    assert nodes or preview, subscription
