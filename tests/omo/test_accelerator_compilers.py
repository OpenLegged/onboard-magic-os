"""Exercise host-side toolchains with real ONNX models and simulated vendor APIs."""

import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from omo.acceleration import compilers
from omo.acceleration.prepare import prepare

ort = pytest.importorskip("onnxruntime")
TESTS = Path(__file__).resolve().parents[1]
MODEL = TESTS / "assets" / "identity.onnx"
CALIBRATION = [{"obs": [[-2.5]]}, {"obs": [[3.25]]}]


def test_inspect_uses_static_fp32_onnx_contract():
    inputs, outputs = compilers.inspect_onnx_ports(MODEL)
    assert inputs == [{"name": "obs", "dtype": "float32", "shape": [1, 1]}]
    assert outputs == [{"name": "action", "dtype": "float32", "shape": [1, 1]}]
    with pytest.raises(ValueError, match="static positive dimensions"):
        compilers.inspect_onnx_ports(TESTS / "fixtures/models/student.onnx")


def test_external_weights_rejected_before_runtime_or_compiler(monkeypatch):
    monkeypatch.setattr(ort, "InferenceSession", lambda *a, **kw: pytest.fail("unexpected load"))
    with pytest.raises(ValueError, match="External ONNX"):
        compilers.inspect_onnx_ports(TESTS / "assets/external_weights.onnx")


@pytest.mark.parametrize("dtype,shape,reason", [
    ("tensor(int32)", [1], "float32"),
    ("tensor(float)", [], "static"),
    ("tensor(float)", [None, 1], "static"),
    ("tensor(float)", [0, 1], "static"),
])
def test_unsupported_outputs_are_rejected(monkeypatch, dtype, shape, reason):
    session = Mock()
    session.get_inputs.return_value = [SimpleNamespace(name="obs", type="tensor(float)", shape=[1])]
    session.get_outputs.return_value = [SimpleNamespace(name="act", type=dtype, shape=shape)]
    factory = Mock(return_value=session)
    monkeypatch.setattr(ort, "InferenceSession", factory)
    with pytest.raises(ValueError, match=reason):
        compilers.inspect_onnx_ports(MODEL)
    factory.assert_called_once_with(MODEL.read_bytes(), providers=["CPUExecutionProvider"])


@pytest.fixture
def toolkit(monkeypatch):
    api = Mock()
    api.config.return_value = None
    api.load_onnx.return_value = api.build.return_value = 0

    def export(path):
        Path(path).write_bytes(b"RKNN")
        return 0

    api.export_rknn.side_effect = export
    monkeypatch.setitem(sys.modules, "rknn.api", SimpleNamespace(RKNN=lambda verbose: api))
    return api


@pytest.mark.parametrize("quant", ["int8", "fp16"])
def test_rknn_compiler_passes_vendor_options_and_calibration(toolkit, tmp_path, quant):
    def build(*, do_quantization, dataset):
        assert do_quantization == (quant == "int8")
        if do_quantization:
            inputs = [np.load(p, allow_pickle=False) for p in Path(dataset).read_text().splitlines()]
            assert all(item.dtype == np.float32 for item in inputs)
            np.testing.assert_array_equal(inputs, [sample["obs"] for sample in CALIBRATION])
        else:
            assert dataset is None
        return 0

    toolkit.build.side_effect = build
    artifact = compilers.create_compiler("rknn").compile(
        MODEL, tmp_path, quant=quant, calib_samples=CALIBRATION if quant == "int8" else None,
        options={"target_platform": "rk3576", "disable_rules": []},
    )
    toolkit.config.assert_called_once_with(
        target_platform="rk3576", quantized_dtype="asymmetric_quantized-8", disable_rules=[],
    )
    toolkit.release.assert_called_once()
    assert not Path(toolkit.load_onnx.call_args.kwargs["model"]).exists()
    assert artifact.path.read_bytes() == b"RKNN" and artifact.format == ".rknn"
    assert artifact.quant == quant and artifact.cosine_sim is None
    assert (artifact.inputs, artifact.outputs) == compilers.inspect_onnx_ports(MODEL)


def test_rknn_dataset_uses_ordered_ordinal_paths(toolkit, tmp_path, monkeypatch):
    names = ["obs/history", "obs/current"]
    ports = [{"name": n, "dtype": "float32", "shape": [1]} for n in names]
    monkeypatch.setattr(compilers, "inspect_onnx_ports", lambda path: (ports, ports))

    def build(*, do_quantization, dataset):
        files = [Path(p) for p in Path(dataset).read_text().split()]
        assert all(p.parent == Path(dataset).parent for p in files)
        assert [np.load(f, allow_pickle=False).item() for f in files] == [1.0, 2.0]
        return 0

    toolkit.build.side_effect = build
    compilers.RknnCompiler().compile(MODEL, tmp_path, calib_samples=[{names[1]: [2], names[0]: [1]}])


@pytest.mark.parametrize("sample", [None, {}, {"obs": [0]}, {"obs": [[np.nan]]}])
def test_invalid_calibration_never_runs_vendor_toolkit(toolkit, sample, tmp_path):
    with pytest.raises(ValueError, match="[Cc]alibration"):
        compilers.RknnCompiler().compile(MODEL, tmp_path, calib_samples=[sample] if sample is not None else None)
    toolkit.config.assert_not_called()


@pytest.mark.parametrize("stage", ["config", "load_onnx", "build", "export_rknn"])
def test_failed_rknn_releases_resources_without_artifact(toolkit, tmp_path, stage):
    getattr(toolkit, stage).side_effect = None
    getattr(toolkit, stage).return_value = -1
    with pytest.raises(RuntimeError, match=stage):
        compilers.RknnCompiler().compile(MODEL, tmp_path, quant="fp16")
    toolkit.release.assert_called_once()
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("march,fmt,tool,target", [
    ("bayes-e", ".bin", "hb_mapper makertbin", "rdk-x5"),
    ("nash-e", ".hbm", "hb_compile", "rdk-s100"),
    ("nash-m", ".hbm", "hb_compile", "nash-m"),
])
def test_bpu_compiler_isolates_openexplorer_workspace(monkeypatch, tmp_path, march, fmt, tool, target):
    monkeypatch.setattr(compilers.shutil, "which", lambda command: command)
    mounts = []

    def run(argv, **kwargs):
        assert argv[:4] == ["docker", "run", "--rm", "-v"]
        assert argv[5] == "registry:5000/oe:v1" and argv[-1].startswith(tool)
        assert kwargs["timeout"] == 600
        assert argv[4].endswith(":/work")
        work = Path(argv[4][:-len(":/work")])
        mounts.append(work)
        cfg = yaml.safe_load((work / "config.yaml").read_text())
        assert cfg["model_parameters"]["march"] == march
        assert cfg["input_parameters"]["input_name"] == "obs"
        assert cfg["calibration_parameters"]["cal_data_dir"] == "/work/calib_0"
        assert (work / "model.onnx").read_bytes() == MODEL.read_bytes()
        samples = [np.fromfile(p, dtype=np.float32).item() for p in sorted((work / "calib_0").glob("*.bin"))]
        assert samples == [-2.5, 3.25]
        (work / "out").mkdir()
        (work / "out" / ("compiled" + fmt)).write_bytes(b"HBM")
        return subprocess.CompletedProcess(argv, 0)

    monkeypatch.setattr(compilers.subprocess, "run", run)
    options = {"docker_image": "registry:5000/oe:v1", "march": march}
    artifact = compilers.create_compiler("bpu").compile(MODEL, tmp_path, options=options, calib_samples=CALIBRATION)
    assert artifact.path.read_bytes() == b"HBM" and artifact.format == fmt
    assert artifact.backend == "bpu" and artifact.quant == "int8" and artifact.cosine_sim is None
    assert not mounts[0].exists()
    samples = tmp_path / "calibration.npz"
    np.savez(samples, obs=np.array([sample["obs"] for sample in CALIBRATION], dtype=np.float32))
    output = tmp_path / "prepared"
    for cached in (False, True):
        spec = prepare(MODEL, output, backend="bpu", options=options, calibration=samples)
        assert spec["cached"] is cached
        assert spec["target"] == target


@pytest.mark.parametrize("opts", [{}, {"docker_image": "--privileged"},
                                  {"docker_image": "oe", "march": "../elsewhere"}])
def test_bpu_rejects_invalid_options_before_docker(opts, tmp_path):
    with pytest.raises(ValueError, match="BPU"):
        compilers.BpuCompiler().compile(MODEL, tmp_path, options=opts, calib_samples=CALIBRATION)


def test_openexplorer_timeout_never_publishes_stale_output(monkeypatch, tmp_path):
    monkeypatch.setattr(compilers.shutil, "which", lambda command: command)
    monkeypatch.setattr(compilers.subprocess, "run", Mock(side_effect=subprocess.TimeoutExpired("docker", 600)))
    with pytest.raises(RuntimeError, match="OpenExplorer"):
        compilers.BpuCompiler().compile(MODEL, tmp_path, options={"docker_image": "oe"}, calib_samples=CALIBRATION)
    assert not list(tmp_path.iterdir())


def test_compiler_plugin_contract_and_builtins(monkeypatch):
    plugin = SimpleNamespace(name="third-party", target_format=".npu", compile=Mock())
    loader = Mock(return_value=lambda: plugin)
    entries = Mock(return_value=[SimpleNamespace(name="bpu", load=loader),
                                 SimpleNamespace(name="third-party", load=loader),
                                 SimpleNamespace(name="invalid", load=lambda: object)])
    monkeypatch.setattr(compilers.importlib.metadata, "entry_points", entries)
    assert isinstance(compilers.create_compiler("bpu"), compilers.BpuCompiler)
    loader.assert_not_called()
    assert compilers.create_compiler("third-party") is plugin
    entries.assert_called_with(group="botlab.hil.compilers")
    with pytest.raises(ValueError, match="must define compile"):
        compilers.create_compiler("invalid")
    with pytest.raises(ValueError, match="Unknown compiler"):
        compilers.create_compiler("unavailable")
