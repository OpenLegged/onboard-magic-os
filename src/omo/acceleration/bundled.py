"""Import a project's precompiled board models only after a fresh, board-local ONNX comparison."""

from __future__ import annotations

import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import zipfile
from pathlib import Path
from typing import NamedTuple

from . import runtime


class BundleFormat(NamedTuple):
    backend: str
    format: str
    quant: str


TARGETS = {
    "rdk-x5": BundleFormat("bpu", ".bin", "int8"),
    "rdk-s100": BundleFormat("bpu", ".hbm", "int8"),
    # A REF extension alone does not specify quantization.
    "huixi-r1": BundleFormat("huixi", ".ref", "native"),
}
_ROOT = Path("assets/models/accelerators")
_MAX_SAMPLES_BYTES = 256 * 1024 * 1024


def check_sample_size(path: Path) -> None:
    """Bound both the compressed file and the arrays NumPy will allocate for a project NPZ."""
    import numpy as np

    if path.stat().st_size > _MAX_SAMPLES_BYTES:
        raise ValueError("validation.npz exceeds 256 MiB")
    try:
        with zipfile.ZipFile(path) as archive:
            if sum(item.file_size for item in archive.infolist()) > _MAX_SAMPLES_BYTES:
                raise ValueError("validation.npz expands beyond 256 MiB")
            for item in archive.infolist():
                with archive.open(item) as stream:
                    version = np.lib.format.read_magic(stream)
                    if version == (1, 0):
                        shape, _, dtype = np.lib.format.read_array_header_1_0(stream)
                    elif version == (2, 0):
                        shape, _, dtype = np.lib.format.read_array_header_2_0(stream)
                    else:
                        raise ValueError("Unsupported validation array header")
                    if (dtype != np.float32 or not shape or min(shape) <= 0
                            or math.prod(shape) * dtype.itemsize != item.file_size - stream.tell()):
                        raise ValueError("Expected complete float32 validation arrays")
    except (zipfile.BadZipFile, EOFError, NotImplementedError, RuntimeError) as exc:
        raise ValueError("Invalid validation.npz") from exc


def _folders(project: Path, target: str) -> list[Path]:
    folder = project / _ROOT / target
    if not folder.is_dir():
        return []
    if any(p.is_symlink() for p in (folder, folder.parent, folder.parent.parent, project / "assets")):
        raise ValueError("Bundle directories cannot be symlinks")
    children = sorted(p for p in folder.iterdir() if p.is_dir() and not p.is_symlink())
    return ([folder] if (folder / "manifest.json").exists() or not children else []) + children


def _file(folder: Path, name: str) -> Path:
    path = folder / name
    if path.is_symlink() or not path.is_file() or not path.stat().st_size:
        raise ValueError(f"Missing or invalid {name}")
    return path


def _package(folder: Path, target: str, spec: dict) -> tuple[Path, Path, bytes]:
    """Bind the cache to the specific bytes, even for older prepare manifests without sample hashes."""
    backend, fmt, quant = TARGETS[target]
    # Only legacy RDK prepare outputs predate the target and validation digest.
    if (spec["backend"] != backend or spec["format"] != fmt or spec["quant"] != quant
            or spec.get("target", target) != target
            or (backend != "bpu" and not {"target", "validation_sha256"} <= spec.keys())):
        raise ValueError(f"Expected a {quant} {backend} {fmt} for {target}")
    binary = _file(folder, "model" + fmt)
    samples = _file(folder, "validation.npz")
    if samples.stat().st_size > _MAX_SAMPLES_BYTES:
        raise ValueError("validation.npz exceeds 256 MiB")
    sample_digest = runtime.file_digest(samples)
    if spec.get("validation_sha256", sample_digest) != sample_digest:
        raise ValueError("validation.npz digest mismatch")
    if runtime.file_digest(binary) != spec["artifact_sha256"]:
        raise ValueError("Compiled model digest mismatch")
    # Only the board chooses the backend, driver options and error thresholds.
    clean = {name: spec[name] for name in ("onnx_sha256", "artifact_sha256", "inputs", "outputs")}
    clean.update(version=1, backend=backend, format=fmt, quant=quant, target=target, validation_sha256=sample_digest)
    if backend == "huixi":
        from .huixi_ref import cache_identity

        clean["runtime_identity"] = cache_identity()
    manifest = json.dumps(clean, sort_keys=True, allow_nan=False).encode()
    return binary, samples, manifest


def _cached(folder: Path, manifest: bytes) -> runtime.Selection | None:
    try:
        if (folder.is_symlink() or (folder / "verified.json").is_symlink()
                or _file(folder, "manifest.json").read_bytes() != manifest):
            return None
        choice = runtime.load_selection(folder)
        if choice.options:
            return None
        runtime.load_artifact(folder)
        return choice
    except (OSError, ValueError, RecursionError):
        return None


def _verify(model: Path, staged: Path, samples: Path, deadline: float) -> None:
    """Run vendor code in a disposable worker, with the same timeout budget as HIL startup."""
    from .auto import _reason

    if time.monotonic() >= deadline:
        raise ValueError("Accelerator verification timed out")
    process = subprocess.Popen(
        [sys.executable, "-m", "omo.acceleration.bundled", str(model.resolve()), str(staged), str(samples)],
        cwd=staged.parent,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace", start_new_session=True,
    )
    try:
        output, _ = process.communicate(timeout=max(0.0, deadline - time.monotonic()))
    except subprocess.TimeoutExpired as exc:
        os.killpg(process.pid, signal.SIGKILL)
        process.communicate()
        raise ValueError("Accelerator verification timed out") from exc
    if process.returncode:
        raise ValueError(f"Accelerator verification failed: {_reason(output)}")


def _resolve(model, package, cache, *, label, wait, deadline, lock):
    binary, samples, manifest = package
    out = cache / runtime.digest(manifest)
    choice = _cached(out, manifest)
    if choice:
        return choice
    if not wait:
        raise ValueError(f"{label} not verified yet, run the project in simulation once")
    remaining = deadline - time.monotonic()
    if remaining <= 0 or not lock.acquire(timeout=remaining):
        raise ValueError("Accelerator verification timed out")
    try:
        choice = _cached(out, manifest)
        if choice:
            return choice
        cache.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=cache, prefix=".verify-") as tmp:
            staged = Path(tmp) / "result"
            staged.mkdir()
            # Never copy a supplied verified.json, plugin, executable or other project file.
            (staged / "manifest.json").write_bytes(manifest)
            shutil.copyfile(binary, staged / binary.name)
            local = Path(tmp) / "validation.npz"
            shutil.copyfile(samples, local)
            _verify(model, staged, local, deadline)
            if not _cached(staged, manifest):
                raise ValueError("Accelerator worker did not produce a valid verification record")
            if out.exists():
                choice = _cached(out, manifest)
                if choice:
                    return choice
                out.rename(Path(tmp) / "invalid")
            staged.rename(out)
        return runtime.load_selection(out)
    finally:
        lock.release()


def prepare_project(project, models, cache, target, *, label, wait, deadline, lock):
    """The administrator's board-local models remain available. Bundles are scoped to this run."""
    from .auto import cpu_reason

    choices = {key: value for key, value in runtime.selected().items() if key in models}
    packages, errors = {}, {}
    reason = f"no verified artifact in {cache}, see docs/acceleration.md"
    try:
        folders = _folders(project, target) if target else []
        if (project / _ROOT).is_dir():
            reason = f"no matching {label} bundle for {target}" if target else "unrecognized RDK board"
    except (OSError, ValueError) as exc:
        folders, reason = [], str(exc)
    for folder in folders:
        try:
            if _file(folder, "manifest.json").stat().st_size > 1024 * 1024:
                raise ValueError("Accelerator manifest exceeds 1 MiB")
            spec, _ = runtime.read_manifest(folder)
        except (OSError, ValueError, RecursionError) as exc:
            reason = f"invalid {label} manifest: {exc}"
            continue
        key = spec["onnx_sha256"]
        if key not in models or key in choices:
            continue
        if key in packages or key in errors:
            errors[key] = f"multiple {target} bundles for the same ONNX"
            continue
        try:
            packages[key] = _package(folder, target, spec)
        except (OSError, ValueError, TypeError, ImportError, RecursionError) as exc:
            errors[key] = str(exc)

    lines = []
    for key, model in models.items():
        if key in packages and key not in errors:
            try:
                # Outside auto.cached()'s digest directories. Only the owning project can select it.
                choices[key] = _resolve(model, packages[key], cache / "packaged" / target,
                                        label=label, wait=wait, deadline=deadline, lock=lock)
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                errors[key] = str(exc)
        if key in choices:
            slower = cpu_reason(choices[key].folder, label)
            if slower:
                del choices[key]
                errors[key] = slower
        elif key not in errors and runtime.verified(cache / key):
            errors[key] = cpu_reason(cache / key, label) or reason
        detail = " ".join(errors.get(key, reason).split())[:360]
        status = label if key in choices else f"CPU ({detail})"
        lines.append(f"omo: {model.relative_to(project)}: {status}")
    return lines, choices


if __name__ == "__main__":
    from .prepare import verify

    try:
        model, staged, samples = map(Path, sys.argv[1:])
        spec, _ = runtime.read_manifest(staged)
        if runtime.file_digest(samples) != spec["validation_sha256"]:
            raise ValueError("Validation samples changed during import")
        check_sample_size(samples)
        verify(model, staged, samples=samples)
    except Exception as exc:
        raise SystemExit(f"omo: error: {exc}") from exc
