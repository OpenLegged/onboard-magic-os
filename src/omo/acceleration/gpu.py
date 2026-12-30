"""Choose a verified ORT provider for each NVIDIA model before starting a controller.

Only the preparation child imports the GPU runtime to benchmark it. The controller opens
the winning configuration on the original ONNX bytes, with the same bound CPU buffers.
There is no benchmarking, compilation request or provider switching in a control step.
"""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from contextlib import closing
from functools import lru_cache
from pathlib import Path

import numpy as np

from . import hardware
from .prepare import MAX_RELATIVE_ERROR, MIN_COSINE, _benchmark_median_ms, _compare, _record
from .runtime import AcceleratorSession, Selection, digest, file_digest, port_map

CPU = "CPUExecutionProvider"
PROVIDERS = {"cuda": "CUDAExecutionProvider", "tensorrt": "TensorrtExecutionProvider"}
LABELS = {"cpu": "CPU", "cuda": "CUDA", "tensorrt": "TensorRT"}
SAMPLES = 16
_SHA = re.compile("[0-9a-f]{64}")
_NO_PROVIDERS = "ONNX Runtime has neither CUDA nor TensorRT"


@lru_cache(maxsize=1)
def _platform() -> str:
    """Invalidate engines across board, driver and runtime changes without probing ORT."""
    paths = [hardware.DEVICE_TREE_MODEL, hardware.NV_TEGRA_RELEASE, Path("/proc/driver/nvidia/version")]
    paths += sorted(Path("/proc/driver/nvidia/gpus").glob("*/information"))
    versions = [hardware._package_version(name) for name in
                ("onnxruntime", "onnxruntime-gpu", "tensorrt", "tensorrt-cu12", "tensorrt-cu13")]
    # On Jetson TensorRT can be a system library without any Python distribution.
    libraries = sorted(str(p) for p in Path("/usr/lib").glob("*-linux-gnu/libnvinfer.so.*"))
    return digest(json.dumps([versions, libraries, [hardware._read_text(p) for p in paths]]).encode())


def _profile(root: Path, ort_threads: int | None) -> tuple[Path, int]:
    from ..adapter.manifest import DEFAULT_ORT_THREADS

    threads = int(os.environ.get("OMO_ORT_THREADS", ort_threads or DEFAULT_ORT_THREADS))
    settings = [_platform(), threads, os.environ.get("OMO_ORT_CPU_OPT", "0"), os.environ.get("CUDA_DEVICE_ORDER"),
                os.environ.get("CUDA_VISIBLE_DEVICES"), os.environ.get("NVIDIA_VISIBLE_DEVICES")]
    return root / digest(json.dumps(settings).encode()), threads


def _choice(folder: Path, report: dict, backend: str, threads: int) -> Selection:
    # Reconstruct options locally. A cache record cannot name a plugin, device or library.
    spec = {
        "backend": backend, "provider": PROVIDERS[backend], "format": ".onnx",
        "quant": "fp16" if backend == "tensorrt" else "fp32",
        "onnx_sha256": report["onnx_sha256"], "inputs": report["inputs"], "outputs": report["outputs"],
    }
    options = {"intra_op_threads": threads}
    if backend == "tensorrt":
        if backend in report["results"]:
            spec["engines"] = report["results"][backend]["engines"]
        options["provider_options"] = {
            "trt_fp16_enable": True, "trt_engine_cache_enable": True,
            "trt_engine_cache_path": str(folder / "engines"),
        }
        # A TensorRT-only build must not require CUDA EP to be registered as well.
        options["fallback_providers"] = ([PROVIDERS["cuda"]] if "cuda" in report["results"] else []) + [CPU]
    return Selection(folder, spec, options, original_onnx=True)


def open_session(model: bytes, choice: Selection) -> AcceleratorSession:
    """Use exactly the provider that passed. Never disguise a failed EP as a GPU session."""
    if "engines" in choice.spec and not _valid_engines(choice.folder, choice.spec["engines"], verify=True):
        raise ValueError("TensorRT engine cache changed since verification")
    session = AcceleratorSession(choice.spec, None, choice.options, onnx_bytes=model)
    if session.info.get("provider") != choice.spec["provider"]:
        session.close()
        raise RuntimeError(f"Failed to activate {choice.spec['provider']}")
    session.info["onnx_sha256"] = choice.spec["onnx_sha256"]
    # Keep local engine cache paths out of the controller log and telemetry.
    session.info.pop("provider_options", None)
    return session


def _fill(bound, rng):
    for value in bound.inputs.values():
        value[...] = rng.normal(0, 0.3, value.shape)


def _measure(reference, candidate) -> dict:
    rng = np.random.default_rng(0)
    cosine, error = 1.0, 0.0
    for _ in range(SAMPLES):
        _fill(reference, rng)
        for name, value in reference.inputs.items():
            candidate.inputs[name][...] = value
        reference.run()
        candidate.run()
        for name, expected in reference.outputs.items():
            actual = candidate.outputs[name]
            if not np.isfinite(actual).all():
                raise ValueError(f"non-finite output {name!r}")
            similarity, relative = _compare(expected, actual)
            cosine, error = min(cosine, similarity), max(error, relative)
    if cosine < MIN_COSINE or error > MAX_RELATIVE_ERROR:
        raise ValueError(f"verification failed (cosine {cosine:.6g}, relative error {error:.6g})")
    _fill(candidate, np.random.default_rng(0))
    return {"median_ms": _benchmark_median_ms(candidate.run), "worst_cosine": cosine,
            "worst_relative_error": error}


def _winner(report: dict) -> str:
    best, fastest = "cpu", report["cpu_median_ms"]
    if type(fastest) not in (int, float) or not math.isfinite(fastest) or fastest <= 0:
        raise ValueError("Invalid CPU timing")
    for backend in PROVIDERS:
        if backend not in report["results"]:
            continue
        score = report["results"][backend]
        if not isinstance(score, dict):
            raise ValueError("Invalid GPU result")
        if "error" in score:
            if not isinstance(score["error"], str):
                raise ValueError("Invalid GPU error")
            continue
        elapsed = score["median_ms"]
        if (any(type(score[k]) not in (int, float) for k in ("median_ms", "worst_cosine", "worst_relative_error"))
                or not math.isfinite(elapsed) or elapsed <= 0 or not MIN_COSINE <= score["worst_cosine"] <= 1
                or not 0 <= score["worst_relative_error"] <= MAX_RELATIVE_ERROR):
            raise ValueError("Invalid GPU verification result")
        if elapsed < fastest:
            best, fastest = backend, elapsed
    return best


def evaluate(model: Path, folder: Path, threads: int) -> None:
    """Isolated worker. Publish a checkpoint after CUDA in case TensorRT takes too long."""
    import onnxruntime as ort
    from botlab.hil.onnx import require_embedded_tensors
    from botlab.inference import ModelSource, OnnxRuntimeBackend

    from .compilers import session_ports

    available = ort.get_available_providers()
    candidates = [name for name, ep in PROVIDERS.items() if ep in available]
    if not candidates:
        raise RuntimeError(_NO_PROVIDERS)
    content = model.read_bytes()
    require_embedded_tensors(content)
    source = ModelSource.from_bytes(model.name, content)
    cpu = OnnxRuntimeBackend(provider=CPU, intra_op_threads=threads,
                             cpu_optimized=os.environ.get("OMO_ORT_CPU_OPT") == "1")
    with closing(cpu.open(source)) as session:
        inputs, outputs = session_ports(session)
        shapes = {p["name"]: tuple(p["shape"]) for p in inputs}
        reference = session.bind(shapes)
        _fill(reference, np.random.default_rng(0))
        report = {
            "version": 1, "onnx_sha256": source.onnx_sha256, "inputs": inputs, "outputs": outputs,
            "samples": SAMPLES, "cpu_median_ms": _benchmark_median_ms(reference.run), "results": {},
        }
        for backend in candidates:
            try:
                choice = _choice(folder, report, backend, threads)
                if backend == "tensorrt":
                    (folder / "engines").mkdir()
                with closing(open_session(content, choice)) as gpu:
                    result = _measure(reference, gpu.bind(shapes))
                if backend == "tensorrt":
                    engines = {p.name: file_digest(p) for p in (folder / "engines").glob("*.engine")}
                    if not engines:
                        raise RuntimeError("TensorRT did not produce a reusable engine")
                    result["engines"] = engines
            except Exception as exc:
                result = {"error": " ".join(str(exc).split())[:250] or type(exc).__name__}
            report["results"][backend] = result
            report["recommended"] = _winner(report)
            _record(folder, report)


def _valid_engines(folder: Path, engines: dict, *, verify: bool) -> bool:
    """Hash binaries only for the model being prepared or opened, never in a status request."""
    directory = folder / "engines"
    if not isinstance(engines, dict) or not engines or directory.is_symlink():
        return False
    if engines.keys() != {path.name for path in directory.glob("*.engine")}:
        return False
    for name, sha in engines.items():
        path = directory / name
        if (path.is_symlink() or not path.is_file() or not _SHA.fullmatch(sha)
                or (verify and file_digest(path) != sha)):
            return False
    return True


def _read(folder: Path, key: str, *, verify: bool = False) -> dict | None:
    """An incomplete, stale or damaged result is never an automatic GPU selection."""
    try:
        report = json.loads((folder / "verified.json").read_bytes())
        if (report["version"] != 1 or report["onnx_sha256"] != key or report["samples"] != SAMPLES
                or not isinstance(report["results"], dict) or not report["results"]
                or not report["results"].keys() <= PROVIDERS.keys()
                or not port_map("input", report["inputs"]) or not port_map("output", report["outputs"])
                or report["recommended"] != _winner(report)):
            return None
        if report["recommended"] == "tensorrt":
            engines = report["results"]["tensorrt"]["engines"]
            if not _valid_engines(folder, engines, verify=verify):
                return None
        return report
    except (KeyError, OSError, TypeError, ValueError, OverflowError):
        return None


def _explicit_sources(manifest: dict):
    # BotLab maps wasm to CPU and webgpu to CUDA. webnn uses the native auto policy.
    for resource in manifest["resources"]:
        if resource["kind"] == "model" and resource.get("provider") in ("wasm", "webgpu"):
            yield resource["source"]


def pinned_sources(folder: Path) -> set[Path]:
    """Skip explicit providers in deployments without executing project code."""
    from botlab.control_plan import PLAN_FILE

    try:
        manifest = json.loads((folder / PLAN_FILE).read_bytes())["manifest"]
        return {folder / source for source in _explicit_sources(manifest)}
    except (OSError, KeyError, TypeError, ValueError):
        # Local source projects have no plan. The controller still checks live declarations.
        return set()


def project_pins(key: str) -> bool:
    """Let the SDK apply an active project's per-resource CPU/CUDA request."""
    host = sys.modules.get("botlab_host")
    # A closed headless run can leave its last declarations in project_state.
    if getattr(host, "_runtime_session", None) is None:
        return False
    state = host.project_state()
    for source in _explicit_sources(state.manifest()):
        path = Path(state.directory) / source
        if path.is_file() and file_digest(path) == key:
            return True
    return False


def selections(root: Path, ort_threads: int | None = None) -> dict[str, Selection]:
    """Read only. In particular a live start cannot trigger an engine build or benchmark."""
    cache, threads = _profile(root, ort_threads)
    choices = {}
    for folder in sorted(cache.glob("[0-9a-f]*")):
        if not _SHA.fullmatch(folder.name):
            continue
        report = _read(folder, folder.name)
        if report and report["recommended"] != "cpu":
            choices[folder.name] = _choice(folder, report, report["recommended"], threads)
    return choices


def _benchmark(model: Path, out: Path, threads: int, deadline: float) -> str | None:
    """Keep vendor library failures out of the manager and never expose partial engines."""
    from .auto import _reason

    if time.monotonic() >= deadline:
        return "GPU preparation timed out, retry at next start"
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent, prefix=".gpu-") as tmp:
        built = Path(tmp) / "result"
        built.mkdir()
        process = subprocess.Popen(
            [sys.executable, "-m", "omo.acceleration.gpu", str(model), str(built), str(threads)],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
            start_new_session=True,
        )
        failure = None
        try:
            output, _ = process.communicate(timeout=max(0.0, deadline - time.monotonic()))
            if process.returncode:
                failure = _reason(output) if output else f"GPU worker exited with {process.returncode}"
                if failure.startswith("omo: error: "):
                    failure = failure[len("omo: error: "):]
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate()
            failure = "GPU preparation timed out"
        report = _read(built, out.name)
        if not report:
            return failure or "GPU verification produced no valid result"
        if failure:
            # The CUDA checkpoint was written before entering TensorRT.
            if report["recommended"] != "cuda" or not (built / "engines").is_dir():
                return failure
            report["results"]["tensorrt"] = {"error": failure}
            _record(built, report)
        if report["recommended"] != "tensorrt":
            shutil.rmtree(built / "engines", ignore_errors=True)
        if out.exists():
            if _read(out, out.name, verify=True):
                return None
            out.rename(Path(tmp) / "invalid")
        built.rename(out)
    return None


def _summary(report: dict) -> str:
    best = report["recommended"]
    times = [f"CPU {report['cpu_median_ms']:.3f} ms"]
    for backend in PROVIDERS:
        if backend in report["results"]:
            result = report["results"][backend]
            detail = result["error"] if "error" in result else f"{result['median_ms']:.3f} ms"
            times.append(f"{LABELS[backend]} {detail}")
    label = "CPU" if best == "cpu" else f"GPU {LABELS[best]}"
    return f"{label} ({', '.join(times)})"


def prepare_project(folder, models, root, ort_threads, *, wait, deadline, lock, bindings=None) -> list[str]:
    """Measure models serially so they don't contend for the GPU while being timed."""
    cache, threads = _profile(root, ort_threads)
    reports = {key: _read(cache / key, key, verify=wait) for key in models}
    missing = wait and None in reports.values()
    held = missing and lock.acquire(timeout=max(0.0, deadline - time.monotonic()))
    lines = []
    unavailable = False
    try:
        for key, path in models.items():
            out = cache / key
            report = reports[key]
            if report is None and missing:
                # A deployment may have completed this model while we waited for the lock.
                report = _read(out, key, verify=True)
            reason = "GPU preparation timed out" if wait else "GPU not verified yet, run the project in simulation once"
            if unavailable:
                reason = _NO_PROVIDERS
            elif report is None and held:
                try:
                    reason = _benchmark(path, out, threads, deadline)
                    unavailable = reason == _NO_PROVIDERS
                except OSError as exc:
                    reason = f"GPU preparation failed: {exc}"
                report = _read(out, key)
            if bindings is not None and report and report["recommended"] != "cpu":
                bindings[key] = _choice(out, report, report["recommended"], threads)
            status = _summary(report) if report else f"CPU ({reason})"
            lines.append(f"omo: {path.relative_to(folder)}: {status}")
    finally:
        if held:
            lock.release()
    return lines


if __name__ == "__main__":
    from ..control_loop import all_cpus

    try:
        all_cpus()
        evaluate(Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3]))
    except Exception as exc:
        raise SystemExit(f"omo: error: {exc}") from exc
