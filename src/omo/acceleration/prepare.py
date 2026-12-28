"""Offline compilation and on-board comparison against the original ONNX graph."""

from __future__ import annotations

import json
import math
import re
import statistics
import tempfile
import time
from contextlib import closing
from pathlib import Path

import numpy as np
from botlab.compat import zip

from .compilers import create_compiler, inspect_onnx_ports
from .runtime import AcceleratorSession, digest, file_digest, load_artifact

MIN_COSINE = 0.99
MAX_RELATIVE_ERROR = 0.10


def _samples(path, inputs):
    """Each named array adds one sample axis before the complete model shape."""
    import numpy as np

    with np.load(path, allow_pickle=False) as archive:
        if sorted(archive.files) != sorted(port["name"] for port in inputs):
            raise ValueError("NPZ must contain exactly the named ONNX inputs")
        batch = {}
        for port in inputs:
            key = port["name"]
            values = archive[key]
            if (values.dtype != np.float32 or not values.ndim or not len(values)
                    or list(values.shape[1:]) != port["shape"] or not np.isfinite(values).all()):
                raise ValueError(f"{key!r} needs finite float32 samples with a sample axis before {port['shape']}")
            batch[key] = values
    if len({len(data) for data in batch.values()}) != 1:
        raise ValueError("All inputs must have the same sample count")
    return [dict(zip(batch, row, strict=True)) for row in zip(*batch.values(), strict=True)]


def _json(data):
    return json.dumps(data, sort_keys=True, allow_nan=False, indent=2) + "\n"


def prepare(model, out, *, backend, quant=None, calibration=None, options=None):
    """Cache one explicit build per directory. Never replace a previously chosen target."""
    quant = quant or ("fp16" if backend == "rknn" else "int8")
    recipe = {
        "version": 1, "onnx_sha256": file_digest(model), "backend": backend, "quant": quant,
        "compiler_options_sha256": digest(_json(options or {}).encode()),
        "calibration_sha256": file_digest(calibration) if calibration else None,
    }
    if out.exists() and any(out.iterdir()):
        spec, _, _ = load_artifact(out)
        if not all(spec.get(k) == v for k, v in recipe.items()):
            raise ValueError("Output directory contains another build. Specify a new --out directory")
        return {"cached": True, "directory": str(out), **spec}

    inputs, outputs = inspect_onnx_ports(model)
    samples = _samples(calibration, inputs) if calibration else None
    compiler = create_compiler(backend)
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as work:
        root = Path(work)
        artifact = compiler.compile(model, root, quant=quant, calib_samples=samples, options=options)
        if (not re.fullmatch(r"\.[a-zA-Z0-9]+", artifact.format) or artifact.backend != backend
                or artifact.quant != quant or artifact.inputs != inputs or artifact.outputs != outputs):
            raise ValueError("Compiler result differs from the requested backend, precision or ONNX ports")
        path = Path(artifact.path)
        if (path.is_symlink() or not path.is_file() or not path.stat().st_size
                or path.resolve().parent != root.resolve()):
            raise ValueError("Compiler must produce a non-empty model file in the build directory")
        if (file_digest(model) != recipe["onnx_sha256"]
                or calibration and file_digest(calibration) != recipe["calibration_sha256"]):
            raise ValueError("Model or calibration data changed during compilation")
        # Publish just the model and contract, never compiler scratch files or samples.
        result = root / "bundle"
        result.mkdir()
        path.rename(result / ("model" + artifact.format))
        spec = {**recipe, "format": artifact.format, "inputs": inputs, "outputs": outputs,
                "artifact_sha256": file_digest(result / ("model" + artifact.format))}
        (result / "manifest.json").write_text(_json(spec), encoding="utf-8")
        result.rename(out)
    return {"cached": False, "directory": str(out), **spec}


def _compare(expected, actual):
    """Check magnitude too. Scaling every motor target by two still has cosine one."""
    import numpy as np

    if actual.shape != expected.shape or not np.isfinite(expected).all():
        raise ValueError("Non-finite reference or mismatched accelerator output shape")
    left, right = (value.astype(np.float64).ravel() for value in (expected, actual))
    ref, got = np.linalg.norm(left), np.linalg.norm(right)
    error = np.linalg.norm(left - right)
    if ref == 0 or got == 0:
        cosine = 1.0 if error == 0 else 0.0
    else:
        cosine = float(np.clip(left @ right / (ref * got), -1, 1))
    return cosine, float(error / max(ref, 1e-6))


def _record(folder, data):
    with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=folder, delete=False) as tmp:
        tmp.write(_json(data))
    Path(tmp.name).replace(folder / "verified.json")


def _benchmark_median_ms(fn, *, warmup: int = 3, runs: int = 9) -> float:
    for _ in range(warmup):
        fn()
    samples = []
    for _ in range(runs):
        t0 = time.perf_counter()
        fn()
        samples.append((time.perf_counter() - t0) * 1000.0)
    return float(statistics.median(samples))


def verify(model, folder, *, samples, options=None, min_cosine=MIN_COSINE, max_relative_error=MAX_RELATIVE_ERROR):
    """Verify each sample/output on this board. A failed recheck invalidates the old result."""
    import onnxruntime as ort

    if not 0 <= min_cosine <= 1 or not math.isfinite(max_relative_error) or max_relative_error < 0:
        raise ValueError("Invalid cosine or relative error threshold")
    spec, fingerprint, path = load_artifact(folder)
    content = model.read_bytes()
    if digest(content) != spec["onnx_sha256"]:
        raise ValueError("Verification requires the original ONNX model for this artifact")
    if inspect_onnx_ports(model) != (spec["inputs"], spec["outputs"]):
        raise ValueError("Accelerator metadata differs from the ONNX ports")
    feeds = _samples(samples, spec["inputs"])
    sess_options = ort.SessionOptions()
    sess_options.intra_op_num_threads = 1
    reference = ort.InferenceSession(content, sess_options=sess_options, providers=["CPUExecutionProvider"])
    _record(folder, {"passed": False})
    worst_cosine, worst_error = 1.0, 0.0
    cpu_median_ms = None
    accel_median_ms = None
    with closing(AcceleratorSession(spec, path, options or {})) as session:
        bound = session.bind({name: tuple(port.shape) for name, port in session._inputs.items()})
        for inputs in feeds:
            expected = reference.run(None, inputs)
            for name, buffer in bound.inputs.items():
                buffer[...] = inputs[name].reshape(buffer.shape)
            bound.run()
            actual = [bound.outputs[name] for name in session._outputs]
            # The session no longer checks: a controller's model node does, once per output.
            for name, result in zip(session._outputs, actual, strict=True):
                if not np.isfinite(result).all():
                    raise ValueError(f"Invalid accelerator output {name!r}: not finite")
            for ref, result in zip(expected, actual, strict=True):
                cosine, error = _compare(ref, result)
                worst_cosine = min(worst_cosine, cosine)
                worst_error = max(worst_error, error)
        if feeds:
            sample_feed = feeds[0]
            for name, buffer in bound.inputs.items():
                buffer[...] = sample_feed[name].reshape(buffer.shape)
            cpu_median_ms = _benchmark_median_ms(lambda: reference.run(None, sample_feed))
            accel_median_ms = _benchmark_median_ms(bound.run)
    passed = worst_cosine >= min_cosine and worst_error <= max_relative_error
    recommended = (
        "cpu"
        if (cpu_median_ms is not None and accel_median_ms is not None and cpu_median_ms <= accel_median_ms)
        else "accelerator"
    )
    report = {"passed": passed, "manifest_sha256": fingerprint, "options": options or {},
              "samples": len(feeds), "min_cosine": min_cosine, "max_relative_error": max_relative_error,
              "worst_cosine": worst_cosine, "worst_relative_error": worst_error,
              "cpu_median_ms": cpu_median_ms, "accel_median_ms": accel_median_ms,
              "recommended": recommended}
    _record(folder, report)
    if not passed:
        raise ValueError(f"Accelerator verification failed. Minimum cosine {worst_cosine:.6g}, "
                         f"maximum relative error {worst_error:.6g}")
    return report
