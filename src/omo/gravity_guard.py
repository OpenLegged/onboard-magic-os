"""Compare the policy's projected gravity with a project-relative reference."""

from __future__ import annotations

import csv
import math
from pathlib import Path

from botlab._compat import is_relative_to, zip

from ._errors import AdapterError
from .contract import _number
from .torque_speed import runtime_with_field


def _require(condition, message):
    if not condition:
        raise AdapterError(message)


def validate_gravity_guard(guard):
    keys = {"reference", "threshold_deg", "count_threshold"}
    _require(isinstance(guard, dict) and guard.keys() == keys,
             "gravity_guard: expected exactly count_threshold, reference, threshold_deg")
    angle = guard["threshold_deg"]
    _require(_number(angle) and 0 < angle < 180, "gravity_guard.threshold_deg: expected 0 < angle < 180")
    count = guard["count_threshold"]
    _require(type(count) is int and count > 0, "gravity_guard.count_threshold: expected a positive integer")
    ref = guard["reference"]
    _require(isinstance(ref, str) and ref == ref.strip() and ref.endswith(".csv")
             and not any(c in ref for c in ("\x00", "\\", ":"))
             and all(part not in ("", ".", "..") for part in ref.split("/")),
             "gravity_guard.reference: expected a project-relative CSV path")


def _read_gravity(path, reference):
    _require(path is not None, "gravity_guard.reference requires a project manifest path")
    try:
        root = Path(path).parent.parent.resolve(strict=True)
        asset = (root / reference).resolve(strict=True)
        _require(is_relative_to(asset, root) and asset.is_file(),
                 "gravity_guard.reference must be a file within the project")
        vectors = []
        with asset.open(encoding="utf-8", newline="") as stream:
            rows = csv.reader(stream, strict=True)
            _require(next(rows, None) == ["frame_id", "gx", "gy", "gz"],
                     "gravity_guard.reference: expected frame_id,gx,gy,gz")
            for index, row in enumerate(rows):
                _require(len(row) == 4 and row[0] == str(index),
                         f"gravity_guard.reference: expected frame {index} and three components")
                vector = tuple(map(float, row[1:]))
                length = math.hypot(*vector)
                _require(math.isfinite(length) and length > 1e-3,
                         f"gravity_guard.reference: invalid gravity at frame {index}")
                vectors.append(tuple(value / length for value in vector))
        _require(vectors, "gravity_guard.reference: missing gravity samples")
        return vectors
    except AdapterError:
        raise
    except (OSError, RuntimeError, ValueError, csv.Error) as exc:
        raise AdapterError(f"gravity_guard.reference: {exc}") from exc


def quaternion_gravity(q):
    _require(isinstance(q, (list, tuple)) and len(q) == 4 and all(map(_number, q)),
             "gravity_guard requires a finite IMU quaternion")
    norm = math.hypot(*q)
    _require(abs(norm - 1) <= 1e-3, "gravity_guard requires a unit IMU quaternion")
    w, x, y, z = (v / norm for v in q)
    return 2 * (w * y - z * x), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)


def policy_gravity(observations, state, *, simulation):
    """Prefer the actual policy input, including HIL samples and calibrated IMU readings."""
    bindings = [b for b in observations.bindings if b["type"] == "obs-projected-gravity"]
    if bindings:
        # A body-specific observation can differ from the base. Prefer the root if present.
        roots = [b for b in bindings if b["data"].get("targetKind") != "body"
                 and b["data"].get("gravityTargetKind") != "body"]
        sources = roots or bindings
        _require(len(sources) == 1, "gravity_guard requires an unambiguous projected gravity observation")
        vector = sources[0]["processor"].output_buffers[0].tolist()
        _require(len(vector) == 3 and abs(math.hypot(*vector) - 1) <= 1e-3,
                 "gravity_guard requires a unit projected gravity vector")
        return vector
    if simulation and state.imu is None:
        import mujoco

        model = observations.model
        offsets = [int(model.jnt_qposadr[i]) + 3 for i, kind in enumerate(model.jnt_type)
                   if kind == mujoco.mjtJoint.mjJNT_FREE]
        _require(len(offsets) == 1, "gravity_guard requires projected gravity or one floating base")
        return quaternion_gravity(state.qpos[offsets[0]:offsets[0] + 4])
    return quaternion_gravity(getattr(state.imu, "orientation", None))


def load_gravity_guard(project):
    runtime = runtime_with_field(project, "gravity_guard")
    if not runtime:
        return None
    spec = runtime["gravity_guard"]
    validate_gravity_guard(spec)
    return GravityGuard(Path(project) / "config/runtime.yaml", spec)


class GravityGuard:
    """Latch on consecutive policy deviations. Held commands never advance the reference."""

    def __init__(self, path, spec):
        self._reference = _read_gravity(path, spec["reference"])
        self._cosine = math.cos(math.radians(spec["threshold_deg"]))
        self._limit = spec["count_threshold"]
        self.reset()

    def reset(self, index=0):
        self._index = index
        self._deviations = self._prior_deviations = 0

    def check(self, vector, *, advance=True):
        _require(self._deviations < self._limit, "gravity_guard already triggered")
        index = self._index if advance else max(0, self._index - 1)
        reference = self._reference[min(index, len(self._reference) - 1)]
        cosine = sum(a * b for a, b in zip(reference, vector, strict=True)) / math.hypot(*vector)
        if cosine >= self._cosine:
            return 0
        deviations = (self._deviations if advance else self._prior_deviations) + 1
        if deviations >= self._limit:
            self._deviations = self._limit
            raise AdapterError(f"gravity_guard triggered at frame {index}")
        return deviations

    def commit(self, deviations):
        """Count a policy frame only after the corresponding computation succeeds."""
        self._prior_deviations, self._deviations = self._deviations, deviations
        self._index += 1
