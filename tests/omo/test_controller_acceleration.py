"""Exercise selected accelerators through OMO controllers, using doubles for vendor SDKs."""

import hashlib
import json
import os
from contextlib import closing
from pathlib import Path

import numpy as np
import pytest
from botlab import open_headless
from botlab.inference import shared_session_pool

from omo import _clock as time
from omo import manage
from omo.acceleration.prepare import verify
from omo.botlab_project import CompiledProject
from omo.contract import CONTROL
from omo.real.sender import latest_sample
from omo.real.worker import open_policy
from omo.sim import SimAdapter
from tests.controller_sample import IDENTITY_ONNX, NEGATE_ONNX, _project
from tests.omo.test_accelerator_drivers import attr
from tests.omo.test_accelerator_drivers import hbm as hbm
from tests.omo.test_accelerator_drivers import lite as lite
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_sender import stamp
from tests.omo.test_real_supervisor import rig as rig
from tests.test_static_control_plan import deployed as deployed


@pytest.fixture(autouse=True)
def clean_env(monkeypatch):
    for name in ("OMO_ACCELERATORS", "OMO_ORT_PROVIDER", "OMO_ORT_THREADS", "OMO_ORT_CPU_OPT"):
        monkeypatch.delenv(name, raising=False)


@pytest.fixture
def verified(tmp_path, hbm, lite):
    """Put one fake binary through the real comparison against ORT on the CPU."""
    hbm.input_shapes["policy"]["obs"] = [1, 1]
    hbm.output_names["policy"] = ["action"]
    hbm.output_shapes["policy"] = {"action": [1, 1]}
    hbm.run.side_effect = lambda data: {"policy": {"action": data["policy"]["obs"]}}
    lite.rknn_runtime.get_in_out_num.return_value = (1, 1)
    lite.rknn_runtime.get_tensor_attr.side_effect = lambda i, is_output: attr(
        "action" if is_output else "obs", [1, 1]
    )
    lite.inference.side_effect = lambda inputs: [inputs[0]]

    def build(backend):
        directory = tmp_path / backend
        directory.mkdir()
        fmt = ".bin" if backend == "bpu" else ".rknn"
        model = tmp_path / "source.onnx"
        model.write_bytes(IDENTITY_ONNX)
        raw = b"fake model"
        (directory / ("model" + fmt)).write_bytes(raw)
        (directory / "manifest.json").write_text(json.dumps({
            "version": 1, "backend": backend, "format": fmt, "quant": "int8",
            "onnx_sha256": hashlib.sha256(IDENTITY_ONNX).hexdigest(),
            "artifact_sha256": hashlib.sha256(raw).hexdigest(),
            "inputs": [{"name": "obs", "shape": [1, 1], "dtype": "float32"}],
            "outputs": [{"name": "action", "shape": [1, 1], "dtype": "float32"}],
        }))
        samples = tmp_path / "samples.npz"
        np.savez(samples, obs=np.array([[[0.4]], [[-0.6]]], dtype=np.float32))
        assert verify(model, directory, samples=samples)["passed"]
        for method in (lite.inference, lite.release, hbm.run, hbm.release):
            method.reset_mock()
        return str(directory)

    return build


@pytest.mark.parametrize("backend", ["rknn", "bpu"])
def test_operator_selection_drives_static_plan_and_releases_handles(
    deployed, verified, lite, hbm, monkeypatch, backend,
):
    folder = verified(backend)
    monkeypatch.setenv("OMO_ACCELERATORS", folder)
    assert manage._host_environment()["OMO_ACCELERATORS"] == folder
    driver, idle = (lite, hbm) if backend == "rknn" else (hbm, lite)
    with closing(CompiledProject(deployed.project_dir)) as controller:
        controller.prepare()
        controller.reset()
        state = SimAdapter(controller.physics.model, controller.physics.data).snapshot()
        infer = lite.inference if backend == "rknn" else hbm.run
        controller.compute(state, simulation=True, parameters={"gain": 0.5})  # first run binds and self-checks
        infer.reset_mock()
        for gain in (0.25, 0.75):
            result = controller.compute(state, simulation=True, parameters={"gain": gain})
            assert result.action.tolist() == [gain]
            telemetry = controller.telemetry()
            assert telemetry["calls"] == 1 and telemetry["inference_ms"] > 0
        (info,) = shared_session_pool().session_info().values()
        assert info["backend"] == backend
        assert info["onnx_sha256"] == hashlib.sha256(IDENTITY_ONNX).hexdigest()
        driver.release.assert_not_called()
    assert infer.call_count == 2
    driver.release.assert_called_once_with()
    idle.release.assert_not_called()
    assert shared_session_pool().session_info() == {}


@pytest.mark.parametrize("select_another_model", [False, True])
def test_board_sdk_and_verified_binary_alone_never_enable_acceleration(
    deployed, verified, hbm, monkeypatch, select_another_model,
):
    folder = verified("bpu")
    if select_another_model:
        # Same project and filename, different model bytes.
        (deployed.project_dir / "assets/policy.onnx").write_bytes(NEGATE_ONNX)
        monkeypatch.setenv("OMO_ACCELERATORS", folder)
    with open_headless(deployed.project_dir) as run:
        assert run.step().action.tolist() == ([-1.0] if select_another_model else [1.0])
        (info,) = shared_session_pool().session_info().values()
        assert "backend" not in info
    hbm.run.assert_not_called()
    hbm.release.assert_not_called()


def test_custom_controller_predict_uses_same_selected_model(tmp_path, verified, monkeypatch, hbm):
    monkeypatch.setenv("OMO_ACCELERATORS", verified("bpu"))
    folder = _project(tmp_path, """
from botlab import Controller

def create_controller(sim):
    class Custom(Controller):
        async def step(self, sample, frame):
            return await actor.predict([0.625])
    return Custom(robot)
""")
    with open_headless(folder) as run:
        run.step()
        step = run.last_output
        assert list(step.control) == [0.625]
        assert step.calls == 1 and step.inference_ms > 0
    hbm.run.assert_called_once()
    hbm.release.assert_called_once_with()


def test_hardware_failure_never_retries_on_ort(deployed, verified, monkeypatch, lite):
    monkeypatch.setenv("OMO_ACCELERATORS", verified("rknn"))
    lite.inference.side_effect = RuntimeError("device disconnected")
    with open_headless(deployed.project_dir) as run:
        with pytest.raises(ValueError, match="device disconnected"):
            run.step()
    lite.inference.assert_called_once()
    lite.release.assert_called_once_with()


def test_selection_reaches_isolated_policy_process(project, rig, verified, monkeypatch, tmp_path, capsys):
    monkeypatch.setenv("OMO_ACCELERATORS", verified("bpu"))
    # The policy starts its own interpreter and can't see the parent SDK doubles.
    (tmp_path / "hbm_runtime.py").write_text("""
class HB_HBMRuntime:
    model_names = ["policy"]
    input_names = {"policy": ["obs"]}
    output_names = {"policy": ["action"]}
    input_shapes = {"policy": {"obs": [1, 1]}}
    output_shapes = {"policy": {"action": [1, 1]}}

    def __init__(self, path):
        assert path.endswith("model.bin")

    def run(self, feeds):
        return {"policy": {"action": feeds["policy"]["obs"]}}
""")
    src = Path(manage.__file__).resolve().parents[1]
    paths = [str(tmp_path), str(src), os.getenv("PYTHONPATH")]
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join(filter(None, paths)))
    path = project / "controller.py"
    source = path.read_text().replace("import Robot", "import Robot, Model, concat")
    source = source.replace(
        "constant([0.9, -1.4])", 'concat([Model("identity.onnx")(robot.joint_position().at(0)), constant([0])])'
    )
    path.write_text(source)
    (project / "identity.onnx").write_bytes(IDENTITY_ONNX)
    rig.guard.clock = time.monotonic
    with open_policy(project, lambda: True, rig.guard) as policy:
        line = capsys.readouterr().err.strip()
        assert line.startswith("omo-inference: ")
        (info,) = json.loads(line[len("omo-inference: "):]).values()
        assert info["backend"] == "bpu"
        first = {**rig.report, "samples": rig.report["samples"][:1]}
        policy.request(rig.guard, latest_sample(rig.guard.manifest, "demo", first, stamp(4)), rig.guard.clock())
        until = time.monotonic() + 2
        while time.monotonic() < until:
            frame = policy.poll(rig.guard)
            if frame or policy.end:
                break
            time.sleep(0.001)
        assert frame and frame.kind == CONTROL, policy.end
        assert policy.telemetry["calls"] == 1 and policy.telemetry["inference_ms"] > 0


def test_accelerator_plugin_discovery_with_legacy_metadata(monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock

    from omo.acceleration import compilers, runtime

    compiler = SimpleNamespace(compile=Mock())
    backend = Mock()
    plugins = {
        "botlab.hil.compilers": [SimpleNamespace(name="other", load=lambda: lambda: compiler)],
        "botlab.hil.backends": [
            SimpleNamespace(name="unrelated", load=lambda: pytest.fail("unexpected backend")),
            SimpleNamespace(name="other", load=lambda: lambda: backend),
        ],
    }
    monkeypatch.setattr(compilers.importlib.metadata, "entry_points", lambda: plugins)
    assert compilers.create_compiler("other") is compiler
    assert runtime.create_backend("other", {}) is backend
