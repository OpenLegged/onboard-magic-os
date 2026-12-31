"""Prepare models for the board's NPU, BPU, RPU or NVIDIA GPU.

Rockchip boards convert ONNX locally. D-Robotics and Huixi boards verify precompiled
artifacts. NVIDIA boards compare ORT providers on the original ONNX. If a model
stays on the CPU, the run log says why.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from ..control_loop import all_cpus
from . import hardware
from .runtime import Selection, file_digest, verification_benchmark, verified

DEVICE_TREE = Path("/proc/device-tree/compatible")
_BUNDLE_LABELS = {"bpu": "BPU", "huixi": "RPU"}
# The browser waits 120 s for a start. Leave room for unpacking and opening the controller.
TIMEOUT = 80.0
#: One batch at a time: a start waits for the conversion its deployment began.
_busy = threading.Lock()


def npu_home() -> Path:
    return Path.home() / ".omo" / "npu"


def cache_home() -> Path:
    return Path.home() / ".omo" / "accelerators"


def _cache_root(board: tuple[str, str]) -> Path:
    backend, chip = board
    return cache_home() / (backend if backend in _BUNDLE_LABELS else chip)


def target() -> tuple[str, str] | None:
    """Prefer board-specific accelerators. Only an isolated worker tries GPU drivers."""
    names = hardware._read_compatible(DEVICE_TREE)
    chip = re.search(r"rockchip,(rk3588|rk3576|rk3568|rk3566|rk3562)", names)
    if chip:
        return "rknn", chip[1]
    huixi = hardware.huixi_target(names)
    if huixi:
        return "huixi", huixi
    if re.search(r"(?:d-robotics|horizon|hobot),", names, re.IGNORECASE) or hardware.rdk_target(names):
        return "bpu", "bpu"
    if hardware.has_nvidia(names):
        return "gpu", "nvidia"
    return None


def enabled() -> bool:
    """Only an explicit artifact list or an empty one (--no-accelerators) turns the automatic choice off.

    A pinned ``OMO_ORT_PROVIDER`` binds the models that stay on ONNX Runtime. The board's own
    RKNN, BPU, Huixi and GPU choices are still made.
    """
    return "OMO_ACCELERATORS" not in os.environ


def project_backend() -> str | None:
    """Backends that need project settings or a run-specific set of artifacts."""
    board = target() if enabled() else None
    if board and (board[0] == "gpu" or board[0] in _BUNDLE_LABELS):
        return board[0]
    return None


def bundle_bindings(backend: str | None) -> dict[str, Selection] | None:
    """An empty binding disables unverified bundles. GPU sessions use the original ONNX."""
    return {} if backend in _BUNDLE_LABELS else None


def converts() -> bool:
    """Whether to prepare models in the background on deployment and service start."""
    return enabled() and target() is not None


def cached(board=None) -> list[Path]:
    """Verified compiled artifacts. GPU decisions use the project's original ONNX."""
    if board is None:
        board = target() if enabled() else None
    if board is None or board[0] == "gpu":
        return []
    result = []
    for folder in sorted(_cache_root(board).glob("[0-9a-f]*")):
        if not verified(folder):
            continue
        recommended, _, _ = verification_benchmark(folder)
        if recommended == "cpu":
            continue
        result.append(folder)
    return result


def _samples(path: Path, inputs) -> None:
    import numpy as np

    rng = np.random.default_rng(0)
    np.savez(path, **{p["name"]: rng.normal(0, 0.3, (16, *p["shape"])).astype(np.float32) for p in inputs})


def _reason(output: str) -> str:
    lines = [line.strip() for line in output.splitlines() if line.strip()]
    errors = [line for line in lines if line.startswith("omo: error: ")]
    return (errors or lines or ["no output"])[-1][:300]


def convert(model: Path, work: Path, chip: str) -> None:
    """Runs in its own process. The vendor compiler gets its own, older dependencies."""
    built, samples = work / "artifact", work / "samples.npz"
    compiler = {**os.environ, "PYTHONPATH": os.pathsep.join(
        [str(npu_home() / "compiler"), *filter(None, [os.environ.get("PYTHONPATH")])])}

    def accelerate(step, *arguments, env=None):
        done = subprocess.run([sys.executable, "-m", "omo", "accelerate", step, str(model), *arguments],
                              text=True, errors="replace", env=env,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if done.returncode:
            raise RuntimeError(_reason(done.stdout))

    accelerate("prepare", "--backend", "rknn", "--out", str(built),
               "--options", json.dumps({"target_platform": chip}), env=compiler)
    _samples(samples, json.loads((built / "manifest.json").read_bytes())["inputs"])
    accelerate("verify", "--artifact", str(built), "--samples", str(samples))


def _convert_process(model: Path, out: Path, chip: str, deadline: float) -> str | None:
    """Convert one model. Returns the reason when it has to stay on the CPU."""
    failed = out.with_suffix(".failed")
    if failed.is_file():
        return failed.read_text(encoding="utf-8")
    # Owned here, so a conversion that is killed leaves nothing behind.
    with tempfile.TemporaryDirectory(dir=str(out.parent), prefix=".build-") as work:
        process = subprocess.Popen(
            [sys.executable, "-m", "omo.acceleration.auto", str(model), work, chip],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
            preexec_fn=all_cpus, start_new_session=True,
        )
        try:
            output, _ = process.communicate(timeout=max(0.1, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate()
            return "conversion did not finish in time and is retried at the next start"
        if process.returncode == 0:
            shutil.rmtree(out, ignore_errors=True)  # A copy that no longer verifies.
            (Path(work) / "artifact").rename(out)
            return None
    reason = _reason(output)
    # The same model and tools fail the same way: do not repeat it at every start.
    failed.write_text(reason, encoding="utf-8")
    return reason


def prepare_project(folder: Path, *, wait: bool = True, timeout: float = TIMEOUT,
                    ort_threads: int | None = None, bindings: dict[str, Selection] | None = None) -> list[str]:
    """Prepare the project's new models. Returns one line per model for the run's log.

    ``wait=False`` only reports. A real robot's start must keep its heartbeat and never waits.
    """
    if not enabled():
        return []
    board = target()
    if board is None:
        return []
    backend, chip = board
    deadline = time.monotonic() + timeout
    models = {}
    pinned = set()
    if backend == "gpu":
        from . import gpu

        pinned = gpu.pinned_sources(folder)
    overrides = set()
    for path in sorted(folder.rglob("*.onnx")):
        key = file_digest(path)
        if path in pinned:
            overrides.add(key)
        models.setdefault(key, path)
    for key in overrides:
        del models[key]
    if not models:
        return []
    cache = _cache_root(board)
    if backend == "gpu":
        if ort_threads is None:
            from ..adapter.manifest import MANIFEST_PATH, project_settings

            ort_threads = project_settings(folder / MANIFEST_PATH).ort_threads
        return gpu.prepare_project(
            folder, models, cache, ort_threads, wait=wait, deadline=deadline, lock=_busy, bindings=bindings,
        )
    if backend in _BUNDLE_LABELS:
        from . import bundled

        # RDK boards share the legacy administrator cache but need chip-specific bundles.
        model_target = hardware.rdk_target(hardware._read_compatible(DEVICE_TREE)) if backend == "bpu" else chip
        lines, choices = bundled.prepare_project(
            folder, models, cache, model_target, label=_BUNDLE_LABELS[backend], wait=wait, deadline=deadline, lock=_busy,
        )
        if bindings is not None:
            bindings.update(choices)
        return lines
    # The service may be converting another project. That does not concern a project that is ready.
    missing = any(not verified(cache / key) for key in models)
    held = wait and missing and _busy.acquire(timeout=max(0.0, timeout))
    try:
        reasons = _convert_missing(models, cache, chip, deadline, held)
    finally:
        if held:
            _busy.release()
    lines = []
    for key, path in models.items():
        if reasons.get(key):
            lines.append(f"omo: {path.relative_to(folder)}: CPU ({reasons[key]})")
            continue
        reason = cpu_reason(cache / key, "NPU")
        status = f"CPU ({reason})" if reason else "NPU"
        lines.append(f"omo: {path.relative_to(folder)}: {status}")
    return lines


def cpu_reason(folder: Path, label: str) -> str | None:
    rec, cpu_ms, accel_ms = verification_benchmark(folder)
    if rec != "cpu":
        return None
    if cpu_ms is None or accel_ms is None:
        return f"faster than {label}"
    return f"faster than {label}: {cpu_ms:.3f} ms vs {accel_ms:.3f} ms"


def _convert_missing(models, cache, chip, deadline, convert_now) -> dict:
    missing = {key: path for key, path in models.items() if not verified(cache / key)}
    reasons = {}
    if missing and not (npu_home() / "compiler").is_dir():
        reasons = dict.fromkeys(missing, f"NPU tools are missing from {npu_home()}, install OMO again")
    elif missing and not convert_now:
        reasons = dict.fromkeys(missing, "not converted yet, run the project in simulation once")
    elif missing:
        cache.mkdir(parents=True, exist_ok=True)
        with ThreadPoolExecutor(max_workers=2) as pool:
            jobs = {key: pool.submit(_convert_process, path, cache / key, chip, deadline)
                    for key, path in missing.items()}
            reasons = {key: job.result() for key, job in jobs.items()}
    return reasons


if __name__ == "__main__":
    try:
        convert(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])
    except Exception as exc:
        raise SystemExit(f"omo: error: {exc}") from exc
