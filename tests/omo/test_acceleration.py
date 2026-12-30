"""Offline builds, explicit board selection and numerical checks through the public CLI."""

import json
import os
import shutil
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from botlab.inference import OnnxSessionPool, controller_inference_info

from omo import manage
from omo._cli import main
from omo.acceleration import runtime
from omo.acceleration.prepare import bundle, prepare, verify
from tests.omo.test_accelerator_compilers import toolkit as toolkit
from tests.omo.test_accelerator_drivers import attr
from tests.omo.test_accelerator_drivers import hbm as hbm
from tests.omo.test_accelerator_drivers import lite as lite

pytest.importorskip("onnxruntime")
MODEL = Path(__file__).parents[1] / "assets/identity.onnx"
OTHER = MODEL.with_name("negate.onnx")


@pytest.fixture(autouse=True)
def clean(monkeypatch):
    for key in ("OMO_ACCELERATORS", "OMO_ORT_PROVIDER", "OMO_ORT_CPU_OPT", "OMO_ORT_THREADS"):
        monkeypatch.delenv(key, raising=False)


@pytest.fixture
def board(tmp_path, lite):
    lite.rknn_runtime.get_in_out_num.return_value = (1, 1)
    lite.rknn_runtime.get_tensor_attr.side_effect = lambda i, is_output: attr(
        "action" if is_output else "obs", [1, 1]
    )
    lite.inference.side_effect = lambda inputs: [inputs[0]]
    samples = tmp_path / "sample.npz"
    np.savez(samples, obs=np.array([[[0.0]], [[-2.0]], [[1.5]]], dtype=np.float32))
    return tmp_path / "board model", samples


def test_cli_preparation_and_validation_do_not_select_a_backend(board, toolkit, capsys, lite):
    folder, samples = board
    build = ["accelerate", "prepare", str(MODEL), "--out", str(folder), "--backend", "rknn"]
    assert main(build) == 0
    assert not json.loads(capsys.readouterr().out)["cached"]
    assert main(build) == 0
    assert json.loads(capsys.readouterr().out)["cached"]
    assert toolkit.build.call_count == 1
    assert set(p.name for p in folder.iterdir()) == {"model.rknn", "manifest.json"}
    assert main([*build, "--options", '{"target_platform":"rk3576"}']) == 1
    assert "another build" in capsys.readouterr().err
    assert main(["accelerate", "verify", str(MODEL), "--artifact", str(folder),
                 "--samples", str(samples), "--options", '{"core_mask":5}']) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["passed"] and report["samples"] == 3 and report["worst_relative_error"] == 0
    assert report["max_absolute_error"] == 0
    assert report["cpu_p95_ms"] >= report["cpu_median_ms"] >= 0
    assert report["accel_p95_ms"] >= report["accel_median_ms"] >= 0
    lite.init_runtime.assert_called_once_with(core_mask=5)
    assert runtime.selected() == {}


def _cli_bundle(board, capsys, target, fmt, subdir, backend, quant):
    root, samples = board
    artifact = samples.with_name("vendor policy" + fmt)
    artifact.write_bytes(b"vendor model")
    folder = root / target / subdir
    assert main(["accelerate", "bundle", str(MODEL), "--artifact", str(artifact),
                 "--samples", str(samples), "--out", str(folder)]) == 0
    assert {p.name for p in folder.iterdir()} == {"manifest.json", "validation.npz", "model" + fmt}
    spec, _, binary = runtime.load_artifact(folder)
    assert spec == {
        "version": 1, "backend": backend, "format": fmt, "target": target, "quant": quant,
        "onnx_sha256": runtime.file_digest(MODEL), "artifact_sha256": runtime.file_digest(artifact),
        "validation_sha256": runtime.file_digest(samples),
        "inputs": [{"name": "obs", "shape": [1, 1], "dtype": "float32"}],
        "outputs": [{"name": "action", "shape": [1, 1], "dtype": "float32"}],
    }
    assert json.loads(capsys.readouterr().out) == {"directory": str(folder), "cached": False, **spec}
    assert binary.read_bytes() == artifact.read_bytes()
    assert (folder / "validation.npz").read_bytes() == samples.read_bytes()
    assert not runtime.verified(folder)
    return folder


@pytest.mark.parametrize("target,fmt,subdir", [("rdk-x5", ".bin", ""), ("rdk-s100", ".hbm", "actor")])
def test_cli_bundle_copies_vendor_files_but_verification_stays_on_board(
    board, hbm, capsys, target, fmt, subdir,
):
    folder = _cli_bundle(board, capsys, target, fmt, subdir, "bpu", "int8")
    hbm.run.assert_not_called()

    hbm.input_shapes = {"policy": {"obs": [1, 1]}}
    hbm.output_names = {"policy": ["action"]}
    hbm.output_shapes = {"policy": {"action": [1, 1]}}
    hbm.run.side_effect = lambda feeds: {"action": feeds["policy"]["obs"]}
    assert verify(MODEL, folder, samples=folder / "validation.npz")["samples"] == 3
    assert runtime.verified(folder)


@pytest.mark.parametrize("subdir", ["", "actor"])
def test_cli_bundle_packages_huixi_ref_without_a_local_runtime(board, capsys, subdir):
    _cli_bundle(board, capsys, "huixi-r1", ".ref", subdir, "huixi", "native")


@pytest.mark.parametrize("fmt,destination", [
    (".ref", "rdk-x5"), (".bin", "huixi-r1"), (".ref", "huixi-r1/rdk-x5"), (".ref", "huixi-r1/a/b"),
    (".rknn", "rdk-x5"), (".bin", "rdk-s100"), (".hbm", "rdk-x5/policy"),
    (".bin", "rdk-s100/rdk-x5"), (".bin", "rdk-x5/a/b"),
])
def test_bundle_rejects_unsupported_format_or_wrong_target(board, fmt, destination):
    root, samples = board
    artifact = samples.with_name("policy" + fmt)
    artifact.write_bytes(b"vendor model")
    with pytest.raises(ValueError, match="rdk-x5|RDK X5"):
        bundle(MODEL, root / destination, artifact=artifact, samples=samples)
    assert not root.exists()


@pytest.mark.parametrize("invalid", ["wrong_name", "wrong_shape", "nonfinite", "object", "broken"])
def test_bundle_never_publishes_invalid_samples(board, invalid):
    root, samples = board
    artifact = samples.with_name("policy.bin")
    artifact.write_bytes(b"vendor model")
    if invalid == "wrong_name":
        np.savez(samples, x=np.ones((1, 1, 1), dtype=np.float32))
    elif invalid == "wrong_shape":
        np.savez(samples, obs=np.ones((1, 1), dtype=np.float32))
    elif invalid == "nonfinite":
        np.savez(samples, obs=np.full((1, 1, 1), np.nan, dtype=np.float32))
    elif invalid == "object":
        np.savez(samples, obs=np.array([[[object()]]], dtype=object))
    else:
        samples.write_bytes(b"invalid NPZ")
    folder = root / "rdk-x5"
    with pytest.raises(ValueError):
        bundle(MODEL, folder, artifact=artifact, samples=samples)
    assert not folder.exists()


def test_bundle_enforces_board_limit_before_loading_compressed_samples(board, monkeypatch):
    root, samples = board
    artifact = samples.with_name("policy.bin")
    artifact.write_bytes(b"vendor model")
    np.savez_compressed(samples, obs=np.zeros((1024, 1, 1), dtype=np.float32))
    assert samples.stat().st_size < 1024
    monkeypatch.setattr("omo.acceleration.bundled._MAX_SAMPLES_BYTES", 1024)
    with pytest.raises(ValueError, match="expands"):
        bundle(MODEL, root / "rdk-x5", artifact=artifact, samples=samples)
    assert not (root / "rdk-x5").exists()


def test_bundle_rejects_empty_or_linked_artifact_and_preserves_existing_files(board):
    root, samples = board
    folder = root / "rdk-x5"
    artifact = samples.with_name("policy.bin")
    artifact.touch()
    with pytest.raises(ValueError, match="non-empty regular file"):
        bundle(MODEL, folder, artifact=artifact, samples=samples)
    alias = artifact.with_name("alias.bin")
    artifact.write_bytes(b"vendor model")
    alias.symlink_to(artifact)
    with pytest.raises(ValueError, match="non-empty regular file"):
        bundle(MODEL, folder, artifact=alias, samples=samples)
    folder.mkdir(parents=True)
    existing = folder / "model.bin"
    existing.write_bytes(b"original")
    with pytest.raises(ValueError, match="empty --out"):
        bundle(MODEL, folder, artifact=artifact, samples=samples)
    assert existing.read_bytes() == b"original"
    assert list(folder.iterdir()) == [existing]


def test_only_user_selected_sha_uses_hardware_and_others_use_ort(board, toolkit, lite, monkeypatch):
    folder, samples = board
    prepare(MODEL, folder, backend="rknn")
    verify(MODEL, folder, samples=samples)
    monkeypatch.setenv("OMO_ACCELERATORS", str(folder))
    monkeypatch.setenv("OMO_ORT_PROVIDER", "CPUExecutionProvider")
    pool = OnnxSessionPool()
    fast = pool.get("camera", str(MODEL))
    ordinary = pool.get("actor", str(OTHER))
    assert pool.get("camera", str(MODEL)) is fast
    # A float16 value: the NPU's memory is the model's native type, and 0.25 survives it exactly.
    inputs = {"obs": np.array([[0.25]], dtype=np.float32)}
    for session, expected in ((fast, inputs["obs"]), (ordinary, -inputs["obs"])):
        bound = session.bind({"obs": (1, 1)})
        bound.inputs["obs"][...] = inputs["obs"]
        bound.run()
        np.testing.assert_array_equal(bound.outputs["action"], expected)
    info = pool.session_info()
    assert info["camera"]["backend"] == "rknn"
    assert info["actor"]["providers"] == ["CPUExecutionProvider"]
    assert "backend" not in info["actor"]
    pool.clear()
    pool.clear()
    assert lite.release.call_count == 2  # Verification and the one live handle.


def test_explicit_serve_flags_override_and_restore_environment(board, toolkit, monkeypatch):
    from omo.ros import serve

    folder, samples = board
    prepare(MODEL, folder, backend="rknn")
    verify(MODEL, folder, samples=samples)
    monkeypatch.setenv("OMO_ACCELERATORS", "old")
    seen = []

    def run(*args, **kwargs):
        seen.append(manage._runtime_record()["inference"])
        return 0

    monkeypatch.setattr(serve, "run", run)
    monkeypatch.setattr("omo.ros.runtime.use_ros_for_service", lambda args: False)
    assert main(["serve", "--device", "test", "--accelerator", str(folder)]) == 0
    assert os.environ["OMO_ACCELERATORS"] == "old"
    assert main(["serve", "--device", "test", "--no-accelerators"]) == 0
    assert os.environ["OMO_ACCELERATORS"] == "old"
    assert seen == [{"provider": "auto", "intra_op_threads": 1, "accelerators": [
        {"backend": "rknn", "onnx_sha256": runtime.file_digest(MODEL)},
    ]}, {"provider": "CPUExecutionProvider", "intra_op_threads": 1}]
    assert str(folder) not in json.dumps(seen)
    assert "OMO_ORT_PROVIDER" not in os.environ and "OMO_ORT_CPU_OPT" not in os.environ


def test_duplicate_selection_and_stale_or_tampered_files_are_refused(board, toolkit, monkeypatch, lite):
    folder, samples = board
    prepare(MODEL, folder, backend="rknn")
    monkeypatch.setenv("OMO_ACCELERATORS", str(folder))
    with pytest.raises(ValueError, match="verified.json"):
        controller_inference_info()
    with pytest.raises(ValueError, match="original ONNX"):
        verify(OTHER, folder, samples=samples)
    verify(MODEL, folder, samples=samples)
    other = folder.with_name("copy")
    shutil.copytree(folder, other)
    monkeypatch.setenv("OMO_ACCELERATORS", os.pathsep.join(map(str, (folder, other))))
    with pytest.raises(ValueError, match="Multiple accelerators"):
        controller_inference_info()
    monkeypatch.setenv("OMO_ACCELERATORS", str(folder))
    (folder / "model.rknn").write_bytes(b"changed")
    with pytest.raises(RuntimeError, match="missing or changed"):
        OnnxSessionPool().get("id", str(MODEL))
    assert lite.init_runtime.call_count == 1
    with (folder / "manifest.json").open("a") as file:
        file.write(" ")
    with pytest.raises(ValueError, match="stale"):
        controller_inference_info()


@pytest.mark.parametrize("gain", [-1.0, 2.0, 0.0, float("nan")])
def test_recheck_rejects_wrong_magnitude_direction_or_nonfinite_and_revokes(
    board, toolkit, lite, monkeypatch, gain,
):
    folder, samples = board
    prepare(MODEL, folder, backend="rknn")
    verify(MODEL, folder, samples=samples)
    lite.inference.side_effect = lambda inputs: [inputs[0] * np.float32(gain)]
    with pytest.raises(ValueError, match="verification failed|Invalid accelerator output"):
        verify(MODEL, folder, samples=samples)
    monkeypatch.setenv("OMO_ACCELERATORS", str(folder))
    with pytest.raises(ValueError, match="failed"):
        controller_inference_info()
    assert lite.release.call_count == 2


def test_calibration_change_cannot_reuse_int8_build(board, toolkit):
    folder, samples = board
    prepare(MODEL, folder, backend="rknn", quant="int8", calibration=samples)
    np.savez(samples, obs=np.ones((1, 1, 1), dtype=np.float32))
    with pytest.raises(ValueError, match="another build"):
        prepare(MODEL, folder, backend="rknn", quant="int8", calibration=samples)
    with pytest.raises(ValueError, match="finite float32"):
        np.savez(samples, obs=np.ones((1, 1), dtype=np.float32))
        prepare(MODEL, folder.with_name("other"), backend="rknn", quant="int8", calibration=samples)


def test_accelerator_plugin_binds_named_buffers_and_frees_handle_on_contract_error(monkeypatch):
    backend = Mock()
    backend.describe.return_value = {"backend": "test", "formats": [".test"]}
    load = Mock(return_value=lambda: backend)
    monkeypatch.setattr(runtime.importlib.metadata, "entry_points", lambda **kw: [SimpleNamespace(load=load)])
    ports = [{"name": key, "dtype": "float32", "shape": [1]} for key in ("a", "b")]
    spec = {"backend": "test", "format": ".test", "inputs": ports, "outputs": ports, "quant": "fp16"}
    backend.load.return_value = (1, ports, [ports[0]])
    with pytest.raises(ValueError, match="output names"):
        runtime.AcceleratorSession(spec, Path("model.test"), {})
    backend.close.assert_called_once_with(1)
    # A plugin without bind() is refused when it loads: there is no per-call path left.
    del backend.bind
    with pytest.raises(ValueError, match="missing bind"):
        runtime.AcceleratorSession(spec, Path("model.test"), {})
    backend.bind = Mock()
    backend.load.return_value = (2, ports[::-1], ports[::-1])
    bound = SimpleNamespace(**{
        "inputs": {key: np.zeros(1, np.float32) for key in ("a", "b")},
        "outputs": {key: np.zeros(1, np.float32) for key in ("a", "b")}, "run": Mock()})
    backend.bind.return_value = bound
    session = runtime.AcceleratorSession(spec, Path("model.test"), {})
    assert [x.name for x in session.get_inputs()] == ["a", "b"]
    assert [x.name for x in session.get_outputs()] == ["a", "b"]
    # The bound buffers must be the ONNX ports: by name, float32 and shape.
    whole = {"inputs": dict(bound.inputs), "outputs": dict(bound.outputs), "run": bound.run}
    for broken in ({"inputs": {**bound.inputs, "c": np.zeros(1, np.float32)}},
                   {"outputs": {key: value for key, value in bound.outputs.items() if key == "b"}},
                   {"outputs": {**bound.outputs, "b": np.zeros((2, 1), np.float32)}},
                   {"outputs": {**bound.outputs, "a": np.zeros(1, np.float64)}}):
        backend.bind.return_value = SimpleNamespace(**{**whole, **broken})
        with pytest.raises(ValueError, match="differ from the ONNX model|expected float32"):
            session.bind({"a": (1,), "b": (1,)})
    backend.bind.return_value = SimpleNamespace(**whole)
    got = session.bind({"a": (1,), "b": (1,)})
    backend.bind.assert_called_with(2)
    got.inputs["a"][:] = 1.0
    got.run()
    bound.run.assert_called_once_with()
    assert got.outputs["a"].item() == 0.0
    session.close()
    backend.close.assert_called_with(2)
    with pytest.raises(RuntimeError, match="closed"):
        session.bind({"a": (1,), "b": (1,)})


def test_cpu_tuning_is_separate_and_opt_in(monkeypatch):
    monkeypatch.setenv("OMO_ORT_PROVIDER", "CPUExecutionProvider")
    monkeypatch.setenv("OMO_ORT_CPU_OPT", "yes")
    with pytest.raises(ValueError, match="OMO_ORT_CPU_OPT"):
        controller_inference_info()
    monkeypatch.setenv("OMO_ORT_CPU_OPT", "1")
    assert manage._host_environment()["OMO_ORT_CPU_OPT"] == "1"
    pool = OnnxSessionPool()
    session = pool.get("cpu", str(MODEL))
    assert session.get_session_options().inter_op_num_threads == 1
    inputs = {"obs": np.ones((1, 1), np.float32)}
    bound = session.bind({"obs": (1, 1)})
    bound.inputs["obs"][...] = inputs["obs"]
    bound.run()
    np.testing.assert_array_equal(bound.outputs["action"], inputs["obs"])
    pool.clear()

def test_installed_gpu_is_not_an_opt_in():
    factory = Mock()
    available = ["CUDAExecutionProvider", "CPUExecutionProvider"]
    pool = OnnxSessionPool(session_factory=factory, available_providers=available)
    pool.get("default", str(MODEL))
    factory.assert_called_once_with(MODEL.read_bytes(), ["CPUExecutionProvider"])
    pool.get("explicit", str(MODEL), requested="cuda")
    factory.assert_called_with(MODEL.read_bytes(), available)
