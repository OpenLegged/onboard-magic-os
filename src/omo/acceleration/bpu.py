"""D-Robotics RDK BPU driver, adapted from botlab-python #49 for OMO controllers."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np


@dataclass
class _Handle:
    runtime: Any
    model: str
    inputs: list[dict]
    outputs: list[dict]


class _Bound:
    """Resident float32 buffers over the model's ports; a run feeds the inputs as they are and
    copies the outputs the runtime allocated into theirs."""

    __slots__ = ("inputs", "outputs", "_handle")

    def __init__(self, handle, inputs, outputs):
        self._handle, self.inputs, self.outputs = handle, inputs, outputs

    def run(self):
        import numpy as np

        handle = self._handle
        if handle.runtime is None:
            raise RuntimeError("BPU model is closed")
        feeds = {}
        for port in handle.inputs:
            name = port["name"]
            value = np.ascontiguousarray(self.inputs[name], dtype=np.float32)
            if value.shape != tuple(port["shape"]):
                raise ValueError(f"Unexpected BPU input shape for {name!r}: {value.shape}")
            feeds[name] = value
        raw = handle.runtime.run({handle.model: feeds})
        if not isinstance(raw, dict):
            raise RuntimeError("BPU inference did not return named outputs")
        values = raw.get(handle.model)
        if not isinstance(values, dict):
            values = raw
        if values.keys() != {port["name"] for port in handle.outputs}:
            raise RuntimeError("BPU inference returned unexpected output names")
        for port in handle.outputs:
            name = port["name"]
            value = np.asarray(values[name])
            if value.shape != tuple(port["shape"]) or value.dtype.kind != "f":
                raise RuntimeError(f"Unexpected BPU output {name!r}: {value.shape}, {value.dtype}")
            np.copyto(self.outputs[name], value)


def _ports(runtime, model, kind):
    names = list(getattr(runtime, f"{kind}_names")[model])
    shapes = getattr(runtime, f"{kind}_shapes")[model]
    dtypes = getattr(runtime, f"{kind}_dtypes", None)
    if not names or len(names) != len(set(names)):
        raise ValueError(f"BPU model must have unique {kind} ports")
    ports = []
    for name in names:
        if not isinstance(name, str) or not name:
            raise ValueError(f"Invalid BPU {kind} port name {name!r}")
        dims = [int(d) for d in shapes[name]]
        if not dims or min(dims) < 1:
            raise ValueError(f"BPU port {name!r} requires static positive dimensions")
        if dtypes is not None:
            dtype = dtypes[model][name]
            if getattr(dtype, "name", dtype) not in ("F32", "float32"):
                raise ValueError(f"BPU port {name!r} requires float32, got {dtype!r}")
        ports.append({"name": name, "dtype": "float32", "shape": dims})
    return ports


def _release(runtime):
    # Some versions own their resources entirely through the Python object.
    release = getattr(runtime, "release", None) or getattr(runtime, "close", None)
    if callable(release):
        release()


class BpuBackend:
    def __init__(self, *, bpu_cores: list[int] | None = None, priority: int | None = None):
        if bpu_cores is not None and (
            not isinstance(bpu_cores, list) or not bpu_cores
            or any(type(c) is not int or c < 0 for c in bpu_cores)
        ):
            raise ValueError("BPU bpu_cores must be a non-empty list of non-negative integers")
        if priority is not None and (type(priority) is not int or not 0 <= priority <= 255):
            raise ValueError("BPU priority must be an integer between 0 and 255")
        self.scheduling = {}
        if bpu_cores is not None:
            self.scheduling["bpu_cores"] = list(bpu_cores)
        if priority is not None:
            self.scheduling["priority"] = priority

    def describe(self):
        return {
            "backend": "bpu", "provider": "HB_HBMRuntime", "formats": [".bin", ".hbm"],
            "dtypes": ["float32"], **self.scheduling,
        }

    def load(self, path: Path):
        try:
            from hbm_runtime import HB_HBMRuntime
        except (ImportError, OSError) as exc:
            raise RuntimeError("RDK BPU requires hbm_runtime on this board") from exc

        runtime = HB_HBMRuntime(str(path))
        try:
            models = list(runtime.model_names)
            if len(models) != 1:
                raise ValueError("BPU controller artifact must contain exactly one model")
            model = models[0]
            inputs = _ports(runtime, model, "input")
            outputs = _ports(runtime, model, "output")
            if self.scheduling:
                if not callable(getattr(runtime, "set_scheduling_params", None)):
                    raise RuntimeError("BPU runtime does not support scheduling options")
                # HB_HBMRuntime associates each scheduling option with the compiled model.
                runtime.set_scheduling_params(**{k: {model: v} for k, v in self.scheduling.items()})
            return _Handle(runtime, model, inputs, outputs), inputs, outputs
        except BaseException:
            _release(runtime)
            raise

    def bind(self, handle: _Handle) -> _Bound:
        if handle.runtime is None:
            raise RuntimeError("BPU model is closed")
        return _Bound(handle, {p["name"]: np.zeros(p["shape"], np.float32) for p in handle.inputs},
                      {p["name"]: np.zeros(p["shape"], np.float32) for p in handle.outputs})

    def close(self, handle: _Handle) -> None:
        if handle.runtime is not None:
            runtime, handle.runtime = handle.runtime, None
            _release(runtime)


def create_backend(**options) -> BpuBackend:
    return BpuBackend(**options)
