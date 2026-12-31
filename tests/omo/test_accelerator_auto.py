import json
import os
import sys

import pytest

from omo.acceleration import auto, hardware, runtime

RK3588 = b"rockchip,rk3588-orangepi-5-plus\0rockchip,rk3588\0"


@pytest.fixture
def board(monkeypatch, tmp_path):
    for name in ("OMO_ACCELERATORS", "OMO_ORT_PROVIDER"):
        monkeypatch.delenv(name, raising=False)
    tree = tmp_path / "compatible"
    tree.write_bytes(RK3588)
    monkeypatch.setattr(auto, "DEVICE_TREE", tree)
    monkeypatch.setattr(hardware, "NV_TEGRA_RELEASE", tmp_path / "nv_tegra_release")
    monkeypatch.setattr(hardware, "NVIDIA_DEVICE", tmp_path / "nvidia0")
    monkeypatch.setattr(auto, "npu_home", lambda: tmp_path / "npu")
    monkeypatch.setattr(auto, "cache_home", lambda: tmp_path / "cache")
    (tmp_path / "npu" / "compiler").mkdir(parents=True)
    project = tmp_path / "project"
    (project / "models").mkdir(parents=True)
    (project / "models" / "a.onnx").write_bytes(b"a")
    (project / "models" / "copy.onnx").write_bytes(b"a")
    return tree, project


def artifact(folder, onnx):
    folder.mkdir(parents=True)
    port = [{"name": "x", "dtype": "float32", "shape": [1, 2]}]
    spec = {"version": 1, "backend": "rknn", "quant": "fp16", "format": ".rknn", "inputs": port, "outputs": port,
            "onnx_sha256": onnx, "artifact_sha256": "0" * 64}
    raw = json.dumps(spec).encode()
    (folder / "manifest.json").write_bytes(raw)
    (folder / "verified.json").write_text(json.dumps(
        {"passed": True, "manifest_sha256": runtime.digest(raw), "options": {}}))


@pytest.mark.parametrize("tree, expected", [
    (RK3588, ("rknn", "rk3588")),
    (b"radxa,rock-4d\0rockchip,rk3576\0", ("rknn", "rk3576")),
    (b"D-Robotics,X5\0", ("bpu", "bpu")),
    (b"rockchip,rk3399\0", None),
    (b"raspberrypi,5-model-b\0", None),
])
def test_board_is_recognised_by_its_device_tree(board, tree, expected):
    board[0].write_bytes(tree)
    assert auto.target() == expected


@pytest.mark.parametrize("tree, board_target, project_backend", [
    (RK3588, ("rknn", "rk3588"), None),
    (b"hobot,rdk-x5\0", ("bpu", "bpu"), "bpu"),
    (b"d-robotics,s100\0", ("bpu", "bpu"), "bpu"),
    (b"hx,r1\0", ("huixi", "huixi-r1"), "huixi"),
    (b"huixi,r1\0", ("huixi", "huixi-r1"), "huixi"),
    (b"unknown\0", ("gpu", "nvidia"), "gpu"),
])
def test_board_routes_take_priority_over_a_visible_nvidia_device(board, tree, board_target, project_backend):
    board[0].write_bytes(tree)
    hardware.NVIDIA_DEVICE.touch()
    assert auto.target() == board_target
    assert auto.converts()
    assert auto.project_backend() == project_backend
    with auto._busy:
        line, = auto.prepare_project(board[1], wait=False)
    assert "CPU (" in line
    assert ("GPU not verified" in line) == (project_backend == "gpu")


@pytest.mark.parametrize("name, value", [("OMO_ACCELERATORS", ""), ("OMO_ACCELERATORS", "/manual")])
def test_explicit_selection_bypasses_all_hardware_probes(board, monkeypatch, name, value):
    monkeypatch.setenv(name, value)
    monkeypatch.setattr(auto, "target", lambda: pytest.fail("unexpected hardware probe"))
    assert auto.project_backend() is None
    assert not auto.converts()
    assert auto.prepare_project(board[1]) == []


def test_new_model_is_converted_once_and_then_selected(board, monkeypatch):
    calls = []

    def convert(model, out, chip, deadline):
        calls.append((model.name, chip))
        artifact(out, out.name)

    monkeypatch.setattr(auto, "_convert_process", convert)
    assert auto.prepare_project(board[1], wait=False) == [
        "omo: models/a.onnx: CPU (not converted yet, run the project in simulation once)"]
    assert runtime.selected() == {} and calls == []
    for _ in range(2):
        assert auto.prepare_project(board[1]) == ["omo: models/a.onnx: NPU"]
    assert calls == [("a.onnx", "rk3588")]
    assert list(runtime.selected()) == [runtime.digest(b"a")]


def test_ready_project_does_not_wait_for_another_projects_conversion(board):
    artifact(auto.cache_home() / "rk3588" / runtime.digest(b"a"), runtime.digest(b"a"))
    with auto._busy:
        assert auto.prepare_project(board[1], timeout=0.0) == ["omo: models/a.onnx: NPU"]


def test_operator_can_turn_it_off(board, monkeypatch):
    artifact(auto.cache_home() / "rk3588" / runtime.digest(b"a"), runtime.digest(b"a"))
    assert runtime.selected()
    monkeypatch.setenv("OMO_ACCELERATORS", "")
    assert auto.prepare_project(board[1]) == [] and runtime.selected() == {}


@pytest.mark.parametrize("provider", ["CPUExecutionProvider", "TensorrtExecutionProvider"])
@pytest.mark.parametrize("tree, project_backend", [
    (RK3588, None), (b"hobot,rdk-x5\0", "bpu"), (b"hx,r1\0", "huixi"), (b"unknown\0", "gpu"),
])
def test_pinned_ort_provider_leaves_board_acceleration_on(board, monkeypatch, tree, project_backend, provider):
    board[0].write_bytes(tree)
    hardware.NVIDIA_DEVICE.touch()
    monkeypatch.setenv("OMO_ORT_PROVIDER", provider)
    assert auto.enabled()
    assert auto.converts() and auto.project_backend() == project_backend
    with auto._busy:
        line, = auto.prepare_project(board[1], wait=False)
    assert "CPU (" in line and ("GPU not verified" in line) == (project_backend == "gpu")


def test_pinned_ort_provider_keeps_the_verified_artifact_selected(board, monkeypatch):
    folder = auto.cache_home() / "rk3588" / runtime.digest(b"a")
    artifact(folder, runtime.digest(b"a"))
    monkeypatch.setenv("OMO_ORT_PROVIDER", "CPUExecutionProvider")
    assert auto.cached() == [folder] and list(runtime.selected()) == [runtime.digest(b"a")]
    assert auto.prepare_project(board[1]) == ["omo: models/a.onnx: NPU"]


def test_why_a_model_stays_on_the_cpu_is_reported(board, monkeypatch, tmp_path):
    (tmp_path / "npu" / "compiler").rmdir()
    assert "CPU (NPU tools are missing" in auto.prepare_project(board[1])[0]
    board[0].write_bytes(b"d-robotics,x5\0")
    assert "CPU (no verified artifact" in auto.prepare_project(board[1])[0]
    board[0].write_bytes(b"unknown\0")
    assert auto.prepare_project(board[1]) == []


@pytest.mark.skipif(sys.platform != "linux", reason="conversion runs on Linux boards")
def test_failure_is_remembered_but_a_timeout_is_retried(board, monkeypatch):
    # A one-byte model fails in the real child process, whichever tools are installed.
    lines = auto.prepare_project(board[1])
    assert lines[0].startswith("omo: models/a.onnx: CPU (")
    failed = auto.cache_home() / "rk3588" / (runtime.digest(b"a") + ".failed")
    assert failed.is_file() and runtime.selected() == {}
    monkeypatch.setattr(auto.subprocess, "Popen", None)
    assert auto.prepare_project(board[1]) == lines
    monkeypatch.undo()
    failed.unlink()
    assert "retried" in auto._convert_process(
        board[1] / "models" / "a.onnx", failed.with_suffix(""), "rk3588", auto.time.monotonic())
    assert not failed.exists() and os.listdir(failed.parent) == []


def test_benchmark_keeps_faster_small_model_on_cpu_and_routes_large_to_npu(board):
    cache = auto.cache_home() / "rk3588"
    fast_cpu = cache / runtime.digest(b"a")
    fast_npu = cache / runtime.digest(b"b")
    for folder, data, rec, cpu_ms, accel_ms in (
        (fast_cpu, b"a", "cpu", 0.015, 0.028),
        (fast_npu, b"b", "accelerator", 1.58, 0.84),
    ):
        folder.mkdir(parents=True, exist_ok=True)
        artifact = folder / "model.rknn"
        artifact.write_bytes(b"rknn-" + data)
        manifest_bytes = json.dumps({
            "version": 1, "backend": "rknn", "quant": "fp16", "format": ".rknn",
            "onnx_sha256": runtime.digest(data), "artifact_sha256": runtime.digest(artifact.read_bytes()),
            "inputs": [{"name": "x", "dtype": "float32", "shape": [1, 4]}],
            "outputs": [{"name": "y", "dtype": "float32", "shape": [1, 2]}],
        }).encode("utf-8")
        (folder / "manifest.json").write_bytes(manifest_bytes)
        (folder / "verified.json").write_text(json.dumps({
            "passed": True, "manifest_sha256": runtime.digest(manifest_bytes), "options": {},
            "cpu_median_ms": cpu_ms, "accel_median_ms": accel_ms, "recommended": rec,
        }), encoding="utf-8")
    (board[1] / "models" / "b.onnx").write_bytes(b"b")
    assert auto.cached() == [fast_npu]
    assert list(runtime.selected().keys()) == [runtime.digest(b"b")]
    lines = auto.prepare_project(board[1])
    assert any("models/a.onnx: CPU (faster than NPU: 0.015 ms vs 0.028 ms)" in line for line in lines)
    assert any("models/b.onnx: NPU" in line for line in lines)
