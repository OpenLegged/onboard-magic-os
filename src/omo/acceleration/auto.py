"""Put a project's models on the board's NPU or BPU without any setting.

A Rockchip board converts each new ONNX model once, compares it with the CPU result and
keeps it by content digest. D-Robotics tools only run on a computer, so a BPU board uses
verified artifacts from the board cache or a project bundle. A model that cannot be
accelerated runs on the CPU, and the run's log says why.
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
from .hardware import rdk_target
from .runtime import Selection, file_digest, verification_benchmark, verified

DEVICE_TREE = Path("/proc/device-tree/compatible")
# The browser waits 120 s for a start. Leave room for unpacking and opening the controller.
TIMEOUT = 80.0
#: One batch at a time: a start waits for the conversion its deployment began.
_busy = threading.Lock()


def npu_home() -> Path:
    return Path.home() / ".omo" / "npu"


def cache_home() -> Path:
    return Path.home() / ".omo" / "accelerators"


def target() -> tuple[str, str] | None:
    """The accelerator this board has, from its device tree."""
    try:
        names = DEVICE_TREE.read_bytes().decode("ascii", "replace")
    except OSError:
        names = ""
    chip = re.search(r"rockchip,(rk3588|rk3576|rk3568|rk3566|rk3562)", names)
    if chip:
        return "rknn", chip[1]
    if re.search(r"(?:d-robotics|horizon|hobot),", names, re.IGNORECASE) or rdk_target(names):
        return "bpu", "bpu"
    return None


def enabled() -> bool:
    """An explicit artifact list, an empty one (--no-accelerators) or a pinned ORT provider wins."""
    return "OMO_ACCELERATORS" not in os.environ and os.environ.get("OMO_ORT_PROVIDER", "auto") == "auto"


def bpu_enabled() -> bool:
    """Only automatic BPU selection needs per-project bindings."""
    return enabled() and target() == ("bpu", "bpu")


def converts() -> bool:
    """Whether to prepare models in the background on deployment and service start."""
    return enabled() and target() is not None


def cached() -> list[Path]:
    """Verified artifacts for this board where the accelerator beats CPU."""
    board = target() if enabled() else None
    if board is None:
        return []
    result = []
    for folder in sorted((cache_home() / board[1]).glob("[0-9a-f]*")):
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
                    bindings: dict[str, Selection] | None = None) -> list[str]:
    """Convert the project's new models. Returns one line per model for the run's log.

    ``wait=False`` only reports. A real robot's start must keep its heartbeat and never waits.
    """
    if not enabled():
        return []
    board = target()
    if board is None:
        return []
    backend, chip = board
    models = {}
    for path in sorted(folder.rglob("*.onnx")):
        models.setdefault(file_digest(path), path)
    cache = cache_home() / chip
    deadline = time.monotonic() + timeout
    if backend == "bpu":
        from . import bpu_bundle

        lines, choices = bpu_bundle.prepare_project(folder, models, cache, DEVICE_TREE,
                                                    wait=wait, deadline=deadline, lock=_busy)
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
