"""Host compilers adapted from botlab-python #49. No vendor SDK is needed on import."""

from __future__ import annotations

import importlib.metadata
import re
import shutil
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Protocol, runtime_checkable

import yaml
from botlab.hil.onnx import require_embedded_tensors

COMPILER_ENTRY_POINT_GROUP = "botlab.hil.compilers"
Ports = List[Dict[str, Any]]


@dataclass(frozen=True)
class CompiledArtifact:
    path: Path
    format: str
    backend: str
    quant: str
    inputs: Ports
    outputs: Ports
    cosine_sim: float | None = None
    reason: str = ""
    sidecar_ports: Path | None = None
    target: str | None = None


@runtime_checkable
class HilCompiler(Protocol):
    name: str
    target_format: str

    def compile(
        self,
        onnx_path: Path,
        output_dir: Path,
        *,
        calib_samples: list[dict[str, Any]] | None = None,
        quant: str = "int8",
        options: dict[str, Any] | None = None,
    ) -> CompiledArtifact: ...


def inspect_onnx_ports(onnx_path: Path) -> tuple[Ports, Ports]:
    """Read the actual ONNX contract on the build host before invoking a compiler."""
    content = Path(onnx_path).read_bytes()
    require_embedded_tensors(content)
    try:
        import onnxruntime as ort
    except ImportError as exc:
        raise RuntimeError("Install onnxruntime on the host to inspect ONNX models") from exc
    try:
        session = ort.InferenceSession(content, providers=["CPUExecutionProvider"])
    except Exception as exc:
        raise ValueError(f"Cannot load ONNX model {onnx_path}: {exc}") from exc
    return session_ports(session)


def session_ports(session) -> tuple[Ports, Ports]:
    """Static float32 contract shared by the compilers and on-board GPU validation."""
    def ports(nodes, kind):
        if not nodes:
            raise ValueError(f"ONNX model has no {kind} ports")
        result = []
        for node in nodes:
            if node.type != "tensor(float)":
                raise ValueError(f"ONNX {kind} {node.name!r} requires float32, got {node.type}")
            if not node.shape or any(type(dim) is not int or dim <= 0 for dim in node.shape):
                raise ValueError(f"ONNX {kind} {node.name!r} needs static positive dimensions, got {node.shape}")
            result.append({"name": node.name, "dtype": "float32", "shape": list(node.shape)})
        return result

    return ports(session.get_inputs(), "input"), ports(session.get_outputs(), "output")


def _calibration_rows(samples, inputs):
    """Honor model input order even if the calibration files use different key order."""
    import numpy as np

    names = {port["name"] for port in inputs}
    for index, sample in enumerate(samples):
        if not isinstance(sample, dict) or set(sample) != names:
            raise ValueError(f"Calibration sample {index} must supply inputs {sorted(names)}")
        row = []
        for port in inputs:
            name = port["name"]
            array = np.asarray(sample[name], dtype=np.float32)
            if list(array.shape) != port["shape"] or not np.isfinite(array).all():
                raise ValueError(f"Calibration sample {index} needs finite {name!r} with shape {port['shape']}")
            row.append(np.ascontiguousarray(array))
        yield row


def _publish(source: Path, output_dir: Path) -> Path:
    """Only expose the vendor output after the entire compile succeeded."""
    if source.is_symlink() or not source.is_file() or not source.stat().st_size:
        raise RuntimeError(f"Compiler did not produce a valid {source.suffix} model")
    output_dir.mkdir(parents=True, exist_ok=True)
    output = output_dir / ("model" + source.suffix)
    with source.open("rb") as src, output.open("xb") as dst:
        shutil.copyfileobj(src, dst)
    return output


class RknnCompiler:
    """Build a Rockchip artifact with rknn-toolkit2 on the host."""

    name = "rknn"
    target_format = ".rknn"

    def compile(self, onnx_path, output_dir, *, calib_samples=None, quant="int8", options=None):
        quant = quant.lower()
        if quant not in ("int8", "fp16"):
            raise ValueError("RKNN quant must be int8 or fp16")
        if quant == "int8" and not calib_samples:
            raise ValueError("INT8 RKNN compilation requires calibration samples")
        opts = dict(options or {})
        platform = opts.pop("target_platform", "rk3588")
        rules = opts.pop("disable_rules", ["fuse_mul_into_sdpa"])
        if opts:
            raise ValueError(f"Unknown RKNN compiler options: {sorted(opts)}")
        try:
            import numpy as np
            from rknn.api import RKNN
        except (ImportError, OSError) as exc:
            raise RuntimeError("Install rknn-toolkit2 on the host to compile .rknn models") from exc

        with tempfile.TemporaryDirectory(prefix="omo-rknn-") as temp:
            work = Path(temp)
            # Use the same private copy for ORT and the vendor toolkit. Port names
            # and project paths never become calibration filenames.
            model = work / "model.onnx"
            shutil.copyfile(onnx_path, model)
            inputs, outputs = inspect_onnx_ports(model)
            dataset = None
            if quant == "int8":
                lines = []
                for index, row in enumerate(_calibration_rows(calib_samples, inputs)):
                    paths = []
                    for port, data in enumerate(row):
                        path = work / f"s{index}_{port}.npy"
                        np.save(path, data, allow_pickle=False)
                        paths.append(str(path))
                    lines.append(" ".join(paths))
                dataset = work / "calibration.txt"
                dataset.write_text("\n".join(lines) + "\n", encoding="utf-8")

            built = work / "model.rknn"
            try:
                rknn = RKNN(verbose=False)
                try:
                    status = rknn.config(target_platform=platform, quantized_dtype="asymmetric_quantized-8",
                                         disable_rules=rules)
                    if status not in (None, 0):
                        raise RuntimeError(f"config failed with code {status}")
                    if rknn.load_onnx(model=str(model)) != 0:
                        raise RuntimeError("load_onnx failed")
                    if rknn.build(do_quantization=quant == "int8", dataset=str(dataset) if dataset else None) != 0:
                        raise RuntimeError("build failed")
                    if rknn.export_rknn(str(built)) != 0:
                        raise RuntimeError("export_rknn failed")
                finally:
                    rknn.release()
            except Exception as exc:
                raise RuntimeError(f"RKNN compilation for {platform} failed: {exc}") from exc
            path = _publish(built, output_dir)
        return CompiledArtifact(path, path.suffix, self.name, quant, inputs, outputs,
                                reason=f"compiled for {platform} ({quant})")


def _bpu_config(march, inputs):
    names = [port["name"] for port in inputs]
    if any(";" in name for name in names):
        raise ValueError("BPU input names cannot contain the OpenExplorer delimiter ';'")
    featuremaps = ";".join(["featuremap"] * len(inputs))
    layouts = ";".join(["NCHW"] * len(inputs))
    return {
        "model_parameters": {
            "onnx_model": "/work/model.onnx",
            "march": march,
            "working_dir": "/work/out",
            "output_model_file_prefix": "model",
        },
        "input_parameters": {
            "input_name": ";".join(names),
            "input_type_rt": featuremaps,
            "input_type_train": featuremaps,
            "input_layout_rt": layouts,
            "input_layout_train": layouts,
        },
        "calibration_parameters": {
            "cal_data_dir": ";".join(f"/work/calib_{index}" for index in range(len(inputs))),
            "cal_data_type": "float32",
        },
        "compiler_parameters": {"compile_mode": "latency", "optimize_level": "O3", "core_num": 1},
    }


class BpuCompiler:
    """Build an RDK X5 (.bin) or S100 (.hbm) model using OpenExplorer in Docker."""

    name = "bpu"
    target_format = ".bin"

    def compile(self, onnx_path, output_dir, *, calib_samples=None, quant="int8", options=None):
        if quant.lower() != "int8" or not calib_samples:
            raise ValueError("RDK BPU requires INT8 with float32 calibration samples")
        opts = dict(options or {})
        image = opts.pop("docker_image", None)
        march = opts.pop("march", "bayes-e")
        if opts:
            raise ValueError(f"Unknown BPU compiler options: {sorted(opts)}")
        if not isinstance(image, str) or not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.:/@-]*", image):
            raise ValueError("BPU requires docker_image set to an OpenExplorer image")
        if not isinstance(march, str) or not re.fullmatch(r"(bayes|nash)-[a-z0-9]+", march):
            raise ValueError("BPU march must identify a bayes or nash target")
        if not shutil.which("docker"):
            raise RuntimeError("Docker is required on the host to run D-Robotics OpenExplorer")

        if march.startswith("nash-"):
            fmt, command = ".hbm", "hb_compile --config /work/config.yaml"
        else:
            fmt, command = ".bin", "hb_mapper makertbin --config /work/config.yaml --model-type onnx"
        with tempfile.TemporaryDirectory(prefix="omo-bpu-") as temp:
            work = Path(temp)
            model = work / "model.onnx"
            shutil.copyfile(onnx_path, model)
            inputs, outputs = inspect_onnx_ports(model)
            cfg = _bpu_config(march, inputs)
            (work / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
            for port in range(len(inputs)):
                (work / f"calib_{port}").mkdir()
            for index, row in enumerate(_calibration_rows(calib_samples, inputs)):
                for port, array in enumerate(row):
                    array.tofile(work / f"calib_{port}" / f"s{index:04d}.bin")
            try:
                proc = subprocess.run(
                    ["docker", "run", "--rm", "-v", f"{work}:/work", image, "bash", "-lc", command],
                    capture_output=True, text=True, errors="replace", timeout=600,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                raise RuntimeError(f"Could not run OpenExplorer: {exc}") from exc
            if proc.returncode:
                detail = (proc.stderr or proc.stdout).strip()[-1200:]
                raise RuntimeError(f"OpenExplorer BPU compile failed ({proc.returncode}): {detail}")
            produced = list((work / "out").glob(f"*{fmt}"))
            if (work / "out").is_symlink() or len(produced) != 1:
                raise RuntimeError(f"Expected a single {fmt} artifact from OpenExplorer")
            path = _publish(produced[0], output_dir)
        return CompiledArtifact(path, fmt, self.name, "int8", inputs, outputs,
                                reason=f"compiled for RDK {march} (int8)",
                                # Keep other chip identifiers explicit so their output cannot
                                # be mistaken for a legacy manifest without a target.
                                target={"bayes-e": "rdk-x5", "nash-e": "rdk-s100"}.get(march, march))


def discover_compilers() -> dict[str, Any]:
    found = {"rknn": RknnCompiler, "bpu": BpuCompiler}
    try:
        entries = importlib.metadata.entry_points(group=COMPILER_ENTRY_POINT_GROUP)
    except TypeError:  # Python 3.8 and 3.9 return a mapping grouped by name.
        entries = importlib.metadata.entry_points().get(COMPILER_ENTRY_POINT_GROUP, ())
    for entry in entries:
        if entry.name:
            found.setdefault(entry.name, entry)
    return found


def create_compiler(name: str) -> HilCompiler:
    entries = discover_compilers()
    if name not in entries:
        raise ValueError(f"Unknown compiler {name!r}, available: {', '.join(sorted(entries))}")
    entry = entries[name]
    try:
        factory = entry.load() if hasattr(entry, "load") else entry
        compiler = factory()
    except Exception as exc:
        raise RuntimeError(f"Cannot load compiler {name!r}: {exc}") from exc
    if not callable(getattr(compiler, "compile", None)):
        raise ValueError(f"Compiler {name!r} must define compile()")
    return compiler
