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
import socket
import subprocess
import threading
from contextlib import closing
from pathlib import Path

import numpy as np
import pytest

from omo.botlab_project import CompiledProject
from omo.host import STANDBY, ControlHost
from omo.remote import RemoteAdapter
from omo.sim import SimAdapter
from omo.web_sim import WebSimulation
from omo.wire import WireBus, omob
from tests.omo.conftest import write_arm_project
from tests.omo.test_hil_subscription import CONTROLLER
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
    assert [entry is not None for entry in report["telemetry"][1:]] == [True] * STEPS
