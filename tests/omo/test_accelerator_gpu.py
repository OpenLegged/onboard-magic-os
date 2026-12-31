"""Automatic NVIDIA selection through the real ONNX binding and controller session pool."""

import json
import os
import subprocess
from contextlib import closing
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from botlab.inference import OnnxSessionPool, shared_session_pool

from omo import manage, standby
from omo._cli import main
from omo.acceleration import auto, cli, gpu, hardware, prepare, runtime
from omo.botlab_project import CompiledProject
from omo.sim import SimAdapter
from tests.controller_sample import IDENTITY_ONNX, NEGATE_ONNX
from tests.omo.deployment_fixture import controller_pythonpath
from tests.omo.test_live import local as local
from tests.omo.test_manage import ARM, PROJECT, Managed, a_host, soon
from tests.omo.test_plan_contract import plan_archive as plan_archive
from tests.omo.test_plan_contract import upload
from tests.omo.test_standby import service as service
from tests.test_static_control_plan import deployed as deployed

ort = pytest.importorskip("onnxruntime")
CPU = gpu.CPU
CUDA, TRT = gpu.PROVIDERS.values()
KEY = runtime.digest(IDENTITY_ONNX)


@pytest.fixture
def board(tmp_path, monkeypatch):
    for name in ("OMO_ACCELERATORS", "OMO_ORT_PROVIDER", "OMO_ORT_THREADS", "OMO_ORT_CPU_OPT",
                 "CUDA_DEVICE_ORDER", "CUDA_VISIBLE_DEVICES", "NVIDIA_VISIBLE_DEVICES"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setattr(auto, "DEVICE_TREE", tmp_path / "compatible")
    monkeypatch.setattr(hardware, "NV_TEGRA_RELEASE", tmp_path / "nv_tegra_release")
    monkeypatch.setattr(hardware, "NVIDIA_DEVICE", tmp_path / "nvidia0")
    monkeypatch.setattr(auto, "cache_home", lambda: tmp_path / "cache")
    monkeypatch.setattr(gpu, "_platform", lambda: "jetson")
    auto.DEVICE_TREE.write_bytes(b"nvidia,jetson-orin-nano\0nvidia,tegra234\0")
    project = tmp_path / "gpu-project"
    project.mkdir()
    (project / "a.onnx").write_bytes(IDENTITY_ONNX)
    return project


@pytest.fixture
def device(board, monkeypatch):
    """Only substitute the vendor providers, clock and process boundary. Use real ORT I/O."""
    real_session = ort.InferenceSession
    state = SimpleNamespace(
        available=[TRT, CUDA, CPU], times={CPU: 3, CUDA: 2, TRT: 1}, wrong=set(), fallback=set(),
        workers=[], opened=[], build_engine=True,
    )

    def session(data, sess_options, providers):
        providers = list(providers)
        primary = providers[0]
        options = {}
        if isinstance(primary, tuple):
            primary, options = primary
        state.opened.append((primary, providers[1:], options, sess_options.intra_op_num_threads))
        if primary == TRT and state.build_engine:
            engine = Path(options["trt_engine_cache_path"]) / "ort.engine"
            if not engine.exists():
                engine.write_bytes(b"compiled")
        if primary in state.wrong:
            data = NEGATE_ONNX
        result = real_session(data, sess_options=sess_options, providers=[CPU])
        if primary not in state.fallback:
            result.get_providers = lambda: [primary, *providers[1:]]
        return result

    def timed(run):
        run()
        return state.times[state.opened[-1][0]]

    def worker(cmd, **kwargs):
        assert cmd[1:3] == ["-m", "omo.acceleration.gpu"] and kwargs["start_new_session"]
        model, out, threads = cmd[3:]
        state.workers.append(Path(model))
        try:
            gpu.evaluate(Path(model), Path(out), int(threads))
        except Exception as exc:
            message = str(exc)
            return SimpleNamespace(returncode=1, communicate=lambda **kw: (message, None))
        return SimpleNamespace(returncode=0, communicate=lambda **kw: ("", None))

    monkeypatch.setattr(ort, "get_available_providers", lambda: state.available)
    monkeypatch.setattr(ort, "InferenceSession", session)
    monkeypatch.setattr(gpu, "_benchmark_median_ms", timed)
    monkeypatch.setattr(gpu, "subprocess", SimpleNamespace(
        Popen=worker, PIPE=subprocess.PIPE, STDOUT=subprocess.STDOUT, TimeoutExpired=subprocess.TimeoutExpired,
    ))
    return state


def test_detect_jetson_and_discrete_without_probing_runtime(board, monkeypatch):
    monkeypatch.setattr(ort, "get_available_providers", lambda: pytest.fail("gateway probed ORT"))
    assert auto.target() == ("gpu", "nvidia") and auto.converts()
    auto.DEVICE_TREE.unlink()
    assert auto.target() is None
    for marker in (hardware.NV_TEGRA_RELEASE, hardware.NVIDIA_DEVICE):
        marker.touch()
        assert auto.target() == ("gpu", "nvidia") and auto.converts()
        assert runtime.selected() == {}
        marker.unlink()


def test_real_preparation_process_on_cpu_only_ort(board, monkeypatch):
    if set(gpu.PROVIDERS.values()).intersection(ort.get_available_providers()):
        pytest.skip("this test exercises a CPU-only ORT installation")
    monkeypatch.setenv("PYTHONPATH", controller_pythonpath())
    line, = auto.prepare_project(board)
    assert "CPU (ONNX Runtime has neither CUDA nor TensorRT)" in line
    assert not runtime.selected() and not list(auto.cache_home().rglob(".gpu-*"))


def test_latency_uses_the_median_after_warmup(monkeypatch):
    calls = []
    times = iter(t for ms in [9, 2, 7, 4, 5, 6, 3, 8, 1] for t in (0, ms / 1000))
    monkeypatch.setattr(prepare, "time", SimpleNamespace(perf_counter=lambda: next(times)))
    assert prepare._benchmark_median_ms(lambda: calls.append(1)) == 5
    assert len(calls) == 12


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), 2.0])
def test_one_bad_value_in_one_output_rejects_the_provider_before_timing(monkeypatch, bad):
    def buffers():
        return {"first": np.ones((1, 2), np.float32), "last": np.ones((1,), np.float32)}

    reference = SimpleNamespace(inputs={}, outputs=buffers(), run=lambda: None)
    candidate = SimpleNamespace(inputs={}, outputs=buffers())
    samples = iter([1] * (gpu.SAMPLES - 1) + [bad])

    def run():
        candidate.outputs["last"][0] = next(samples)

    candidate.run = run
    monkeypatch.setattr(gpu, "_benchmark_median_ms", lambda fn: pytest.fail("timed invalid output"))
    with pytest.raises(ValueError, match="non-finite|verification failed"):
        gpu._measure(reference, candidate)


@pytest.mark.parametrize("cuda,trt,expected", [
    (1, 2, "cuda"), (2, 1, "tensorrt"), (1, 1, "cuda"), (3, 3, "cpu"), (5, 6, "cpu"),
])
def test_fastest_valid_provider_per_digest_and_no_rebenchmark(board, device, cuda, trt, expected):
    device.times.update({CUDA: cuda, TRT: trt})
    (board / "copy.onnx").write_bytes(IDENTITY_ONNX)
    lines = auto.prepare_project(board)
    assert len(lines) == 1
    assert "CPU 3.000 ms" in lines[0] and f"CUDA {cuda}.000 ms, TensorRT {trt}.000 ms" in lines[0]
    assert gpu.LABELS[expected] in lines[0].split(" (")[0]
    assert [item[0] for item in device.opened] == [CPU, CUDA, TRT]
    assert device.opened[2][1] == [CUDA, CPU]
    assert device.opened[2][2]["trt_fp16_enable"] and device.opened[2][2]["trt_engine_cache_enable"]
    with auto._busy:
        assert auto.prepare_project(board, wait=False) == auto.prepare_project(board, timeout=0) == lines
    assert device.workers == [board / "a.onnx"]
    assert not list(auto.cache_home().rglob("*.onnx"))
    assert bool(list(auto.cache_home().rglob("*.engine"))) == (expected == "tensorrt")
    if expected == "cpu":
        assert runtime.selected() == {}
    else:
        assert runtime.selected()[KEY].spec["backend"] == expected
    pool = OnnxSessionPool()
    pool.get("model", str(board / "a.onnx"))
    info = pool.session_info()["model"]
    assert info["providers"][0] == gpu.PROVIDERS.get(expected, CPU)
    assert "provider_options" not in info
    pool.clear()


def test_two_models_can_use_different_providers(board, device):
    (board / "b.onnx").write_bytes(NEGATE_ONNX)
    # The incorrect provider returns negate(x) for either model. Only b can pass.
    device.wrong.add(TRT)
    first, second = auto.prepare_project(board)
    assert "GPU CUDA" in first and "verification failed" in first
    assert "GPU TensorRT" in second
    models = runtime.describe_model_backends()
    assert models == {
        KEY: {"backend": "cuda", "provider": CUDA, "precision": "fp32"},
        runtime.digest(NEGATE_ONNX): {"backend": "tensorrt", "provider": TRT, "precision": "fp16"},
    }


@pytest.mark.parametrize("available,expected", [([CPU, CUDA], "CUDA"), ([CPU, TRT], "TensorRT")])
def test_an_individual_provider_can_win(board, device, available, expected):
    device.available = available
    assert f"GPU {expected}" in auto.prepare_project(board)[0]
    assert device.opened[-1][1] == [CPU]


def test_no_gpu_provider_and_unverified_real_start(board, device):
    device.available = [CPU]
    (board / "b.onnx").write_bytes(NEGATE_ONNX)
    with auto._busy:
        assert "CPU (GPU not verified" in auto.prepare_project(board, wait=False)[0]
    assert device.workers == []
    lines = auto.prepare_project(board)
    assert len(lines) == 2 and all("CPU (ONNX Runtime has neither CUDA nor TensorRT)" in line for line in lines)
    assert len(device.workers) == 1
    assert not runtime.selected() and not device.opened


def test_silent_ep_fallback_and_bad_numeric_results_are_rejected(board, device):
    device.fallback.add(CUDA)
    device.wrong.add(TRT)
    line, = auto.prepare_project(board)
    assert "a.onnx: CPU" in line and "failed to initialize" in line and "verification failed" in line
    assert not runtime.selected()


def test_trt_must_actually_produce_an_engine(board, device):
    device.build_engine = False
    line, = auto.prepare_project(board)
    assert "GPU CUDA" in line and "TensorRT did not produce a reusable engine" in line


def test_model_threads_hardware_runtime_and_device_visibility_invalidate_cache(board, device, monkeypatch):
    auto.prepare_project(board, ort_threads=2)
    assert all(item[-1] == 2 for item in device.opened)
    assert not runtime.selected()
    monkeypatch.setenv("OMO_ORT_THREADS", "2")
    assert runtime.selected()[KEY].options["intra_op_threads"] == 2
    for name, value in (("CUDA_VISIBLE_DEVICES", "1"), ("NVIDIA_VISIBLE_DEVICES", "0,1"),
                        ("CUDA_DEVICE_ORDER", "PCI_BUS_ID"), ("OMO_ORT_CPU_OPT", "1")):
        with monkeypatch.context() as env:
            env.setenv(name, value)
            assert manage._host_environment()[name] == value
            assert not runtime.selected()
    monkeypatch.setattr(gpu, "_platform", lambda: "different-driver")
    assert not runtime.selected()
    (board / "a.onnx").write_bytes(NEGATE_ONNX)
    auto.prepare_project(board)
    assert list(runtime.selected()) == [runtime.digest(NEGATE_ONNX)]


def test_explicit_controller_policy_wins_over_auto_cache(board, device, monkeypatch):
    auto.prepare_project(board)
    assert runtime.selected()
    monkeypatch.setenv("OMO_ACCELERATORS", "")
    assert not auto.converts() and not runtime.selected() and auto.prepare_project(board) == []


@pytest.mark.parametrize("provider", [CPU, CUDA])
def test_pinned_ort_provider_keeps_the_verified_gpu_choice(board, device, monkeypatch, provider):
    lines = auto.prepare_project(board)
    monkeypatch.setenv("OMO_ORT_PROVIDER", provider)
    assert auto.converts() and runtime.selected()[KEY].spec["backend"] == "tensorrt"
    assert auto.prepare_project(board) == lines and device.workers == [board / "a.onnx"]


def test_engine_tampering_rejected_at_open_and_repaired_in_simulation(board, device):
    auto.prepare_project(board)
    choices = runtime.selected()
    path = choices[KEY].folder / "engines" / "ort.engine"
    path.write_bytes(b"modified")
    with pytest.raises(ValueError, match="engine cache changed"):
        runtime.open_selected(IDENTITY_ONNX, choices)
    assert "GPU TensorRT" in auto.prepare_project(board)[0]
    assert path.read_bytes() == b"compiled" and len(device.workers) == 2
    path.unlink()
    assert not runtime.selected()


@pytest.mark.parametrize("damage", ["broken", "key", "winner", "cosine", "elapsed", "samples", "engines", "ports"])
def test_stale_or_invalid_report_is_never_loaded(board, device, damage):
    auto.prepare_project(board)
    path = runtime.selected()[KEY].folder / "verified.json"
    report = json.loads(path.read_bytes())
    result = report["results"]["tensorrt"]
    if damage == "key":
        report["onnx_sha256"] = "0" * 64
    elif damage == "winner":
        report["recommended"] = "cuda"
    elif damage == "cosine":
        result["worst_cosine"] = 0.7
    elif damage == "elapsed":
        result["median_ms"] = -1
    elif damage == "samples":
        report["samples"] = 0
    elif damage == "engines":
        result["engines"] = {"../fake.engine": "a" * 64}
    elif damage == "ports":
        report["inputs"][0]["shape"] = [0, 1]
    path.write_text("{" if damage == "broken" else json.dumps(report))
    assert not runtime.selected()
    assert "CPU (GPU not verified" in auto.prepare_project(board, wait=False)[0]
    assert len(device.workers) == 1


def test_timeout_keeps_a_verified_cuda_checkpoint_and_no_partial_engines(board, device, monkeypatch):
    def interrupted(cmd, **kwargs):
        device.available = [CUDA, CPU]
        folder = Path(cmd[-2])
        gpu.evaluate(Path(cmd[-3]), folder, int(cmd[-1]))
        (folder / "engines").mkdir()
        (folder / "engines" / "unfinished.engine").touch()

        def communicate(timeout=None):
            if timeout is not None:
                raise subprocess.TimeoutExpired(cmd, timeout)
            return "", None

        return SimpleNamespace(pid=987, communicate=communicate)

    killed = []
    monkeypatch.setattr(gpu.subprocess, "Popen", interrupted)
    monkeypatch.setattr(gpu.os, "killpg", lambda pid, sig: killed.append(pid))
    line, = auto.prepare_project(board)
    assert "GPU CUDA" in line and "timed out" in line and killed == [987]
    assert runtime.selected()[KEY].spec["backend"] == "cuda"
    assert not list(auto.cache_home().rglob("*.engine"))


def test_expired_budget_and_standalone_choice(board, device, capsys):
    assert "timed out" in auto.prepare_project(board, timeout=0)[0]
    with cli.selection([], host_project=board):
        assert not runtime.selected() and os.environ["OMO_ORT_PROVIDER"] == CPU
    assert not device.workers
    with cli.selection(None, host_project=board):
        assert runtime.selected()[KEY].spec["backend"] == "tensorrt"
    assert "GPU TensorRT" in capsys.readouterr().err


def test_controller_runs_original_model_with_verified_gpu_and_never_retries(board, device, deployed):
    directory = deployed.project_dir
    assert "GPU TensorRT" in auto.prepare_project(directory)[0]
    with closing(CompiledProject(directory)) as controller:
        controller.prepare()
        controller.reset()
        state = SimAdapter(controller.physics.model, controller.physics.data).snapshot()
        result = controller.compute(state, simulation=True, parameters={"gain": 0.25})
        assert result.action.tolist() == [0.25]
        info, = shared_session_pool().session_info().values()
        assert info["backend"] == "tensorrt" and info["onnx_sha256"] == KEY
        assert device.opened[-1][2]["trt_engine_cache_path"] == str(runtime.selected()[KEY].folder / "engines")
    assert not shared_session_pool().session_info()
    device.fallback.add(TRT)
    attempts = len(device.opened)
    with pytest.raises(RuntimeError, match="failed to initialize"):
        OnnxSessionPool().get("model", str(board / "a.onnx"))
    assert len(device.opened) == attempts + 1


def test_omo_sim_warms_up_once_and_force_cpu_ignores_cached_gpu(board, device, deployed, capsys):
    command = ["sim", str(deployed.project_dir), "--seconds", "0.02"]
    assert main(command) == 0
    err = capsys.readouterr().err
    assert "GPU TensorRT" in err and TRT in err
    assert main([*command, "--no-accelerators"]) == 0
    err = capsys.readouterr().err
    assert CPU in err and TRT not in err
    assert len(device.workers) == 1
    assert "OMO_ORT_THREADS" not in os.environ and "OMO_ACCELERATORS" not in os.environ


@pytest.mark.parametrize("provider,expected", [("wasm", CPU), ("webgpu", CUDA)])
def test_project_model_provider_still_wins_with_a_cached_gpu(board, device, deployed, provider, expected):
    from botlab._control_plan import PLAN_FILE
    from botlab._project import load_project
    from botlab._release import _compiled_plan

    folder = deployed.project_dir
    auto.prepare_project(folder)
    assert runtime.selected()[KEY].spec["backend"] == "tensorrt"
    source = folder / "controller.py"
    source.write_text(source.read_text().replace(
        'Model("assets/policy.onnx")', f'Model("assets/policy.onnx", provider="{provider}")',
    ))
    (folder / PLAN_FILE).unlink()
    (folder / PLAN_FILE).write_bytes(_compiled_plan(load_project(folder))[1])
    assert auto.prepare_project(folder) == []
    with closing(CompiledProject(folder)) as controller:
        controller.prepare()
        controller.reset()
        state = SimAdapter(controller.physics.model, controller.physics.data).snapshot()
        controller.compute(state, simulation=True)
        info, = shared_session_pool().session_info().values()
        assert info["providers"][0] == expected and "backend" not in info


def test_run_reports_only_its_own_models_when_gpu_profiles_are_shared(service, board, device, tmp_path):
    other = tmp_path / "another-project"
    other.mkdir()
    (other / "b.onnx").write_bytes(NEGATE_ONNX)
    auto.prepare_project(other, ort_threads=2)
    assert runtime.digest(NEGATE_ONNX) in runtime.selected(ort_threads=2)

    prepared = service._prepare_models(board, 2)
    assert prepared.bindings is None
    assert list(prepared.runtime["model_backends"]) == [KEY]
    (board / "a.onnx").unlink()
    empty = service._prepare_models(board, 2, wait=False)
    assert "model_backends" not in empty.runtime
    assert len(device.workers) == 2


def test_managed_deployment_warms_up_and_reports_the_same_choice_for_hil(tmp_path, device, monkeypatch):
    monkeypatch.setenv("CUDA_VISIBLE_DEVICES", "1")
    script = f"""
from pathlib import Path
from omo.acceleration import auto, gpu, runtime
auto.DEVICE_TREE = Path({str(auto.DEVICE_TREE)!r})
auto.cache_home = lambda: Path({str(auto.cache_home())!r})
gpu._platform = lambda: "jetson"
choice = runtime.selected()[{KEY!r}]
print('child', choice.spec['backend'], choice.options['intra_op_threads'])
"""
    with closing(Managed(tmp_path / "gateway", command=a_host(script))) as page:
        page.connect()
        ref = page.deploy([*ARM, ("assets/policy.onnx", IDENTITY_ONNX),
                           ("config/sim2real.yaml", b"inference: {ort_threads: 2}")])
        soon(lambda: KEY in page.ask("status")["runtime"].get("model_backends", {}))
        reply = page.ask("start", project_id=PROJECT["id"], build_id=ref["current_build_id"], seconds=0.1)
        assert reply["ok"], reply
        assert reply["run"]["runtime"]["model_backends"][KEY]["backend"] == "tensorrt"
        run = page.hear("run.ended")["run"]
        assert run["ended"] == "finished", run
        assert any("GPU TensorRT" in line for _, line in run["lines"])
        assert "child tensorrt 2" in [line for _, line in run["lines"]]
        assert len(device.workers) == 1


def test_real_start_does_not_wait_for_unverified_model_or_run_a_worker(local, device, monkeypatch):
    from tests.omo import test_authority_lifecycle
    from tests.omo.test_live import STREAM, _profile

    page, _ = local
    monkeypatch.setattr(manage, "converts", lambda: False)  # leave the deployment cold
    monkeypatch.setattr(test_authority_lifecycle, "ARM", [*ARM, ("assets/model.onnx", IDENTITY_ONNX)])
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    args = test_authority_lifecycle.deploy(page, _profile().document, True)
    args.pop("seconds")
    args["stream"] = STREAM
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    with auto._busy:
        reply = page.ask("start", mode="real", device="demo", confirm_motion=True, **args)
        assert reply["ok"], reply
    run = page.ask("stop")["run"]
    assert any("CPU (GPU not verified" in line for _, line in run["lines"])
    assert not device.workers


@pytest.mark.parametrize("winner", ["cuda", "tensorrt"])
def test_preloaded_worker_tracks_gpu_verification_and_engines(service, device, plan_archive, winner):
    device.times[gpu.PROVIDERS[winner]] = 0.25
    manifest, data = plan_archive()
    upload(service, manifest, data)
    key = manifest["project"]["id"], manifest["build_id"]
    with service._preload_project(key) as spec:
        folder, env, settings, _, _, prepared = spec
        assert prepared.bindings is None and "OMO_ACCELERATORS" not in env
        assert gpu.LABELS[winner] in prepared.lines[0].split(" (")[0]
        assert service._runtime["model_backends"][KEY]["backend"] == winner
        assert env["OMO_ORT_THREADS"] == str(settings.ort_threads)
        files = standby._identity(folder, prepared.bindings, ort_threads=settings.ort_threads)
        choice = runtime.selected(ort_threads=settings.ort_threads)[KEY]
        assert choice.folder / "verified.json" in files
        assert choice.folder / "model.onnx" not in files
        if winner == "tensorrt":
            engine = choice.folder / "engines" / "ort.engine"
            assert engine in files
            engine.write_bytes(b"changed engine")
        else:
            (choice.folder / "verified.json").unlink()
        assert files != standby._identity(folder, prepared.bindings, ort_threads=settings.ort_threads)
        assert len(device.workers) == 1
