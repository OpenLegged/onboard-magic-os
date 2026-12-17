"""Fast readers for validated simulation coordinates and measured inputs.

No sensor data or previous outputs are cached. Unsupported configurations
and changes to an existing binding use the regular reader of botlab-python,
which this module defers to. The readers read one state the caller supplies
(``Observations.fill``): a whole-model ``qpos`` / ``qvel``, addressed through
the offsets a binding carries.
"""

import numpy as np
from botlab.observations import observation_mapping, projected_gravity_from_quaternion

from ._kernel import native


def _slice(field, start, width):
    span = slice(start, start + width)

    def read(data, _action):
        return getattr(data, field)[span].astype(np.float32)

    return read


def _coefficients(values):
    if values is None:
        return ()
    return tuple(map(float, np.atleast_1d(values)))


def prepare_reader(binding, model, roots, *, measured=False):
    """Resolve static addresses once. Return None for the general reader."""
    if native is None or type(binding) is not dict:
        return None
    kind, config = binding["type"], binding["data"]
    if type(config) is not dict or (not measured and config.get("imuSensors")):
        return None
    if config.get("targetKind") == "body" or config.get("gravityTargetKind") == "body":
        return None
    p, v = binding.get("qposOffset", 0), binding.get("qvelOffset", 0)
    dim = config.get("dim")
    if type(dim) is not int or dim <= 0 or type(p) is not int or type(v) is not int:
        return None
    free = roots.get(p) == v
    if measured and kind in ("obs-imu", "obs-base-ang-vel", "obs-projected-gravity"):
        # The ordinary fallback must still read the IMU from RobotState.
        source = "imu-gravity" if kind == "obs-projected-gravity" else "imu"
        start = 4 if kind == "obs-base-ang-vel" else 0
        dim = 7 if kind == "obs-imu" else 3
        read = None
    elif kind == "obs-dof-pos" and (free or measured):
        source, start = "qpos", p + (7 if free else 0)
        if dim > model.nq - start:
            return None
        read = _slice("qpos", start, dim)
    elif kind == "obs-dof-vel" and (free or measured):
        source, start = "qvel", v + (6 if free else 0)
        if dim > model.nv - start:
            return None
        read = _slice("qvel", start, dim)
    elif kind == "obs-base-ang-vel" and free and config.get("rootAngularVelocityFrame") == "body":
        source, start = "qvel", v + 3
        dim = 3
        read = _slice("qvel", v + 3, dim)
    elif kind == "obs-base-height" and free:
        source, start = "qpos", p + 2
        dim = 1
        read = _slice("qpos", p + 2, dim)
    elif kind == "obs-projected-gravity" and free:
        source, start = "gravity", p + 3
        dim = 3
        def read(data, action):
            return projected_gravity_from_quaternion(data.qpos[p + 3:p + 7].astype(np.float32))
    elif kind == "obs-actions":
        # Single-robot plans also carry an owner. Both fast paths decline
        # action mappings so the SDK can select the owner's vector for groups.
        source, start = "action", 0
        def read(data, action):
            if (type(action) is np.ndarray and action.shape == (dim,) and action.dtype == np.float32
                    and np.isfinite(action).all()):
                return action.copy()
            return None
    else:
        return None

    fields = []
    for key, value in config.items():
        if type(value) in (tuple, list):
            if not all(type(x) in (int, float, str, bool) for x in value):
                return None
            value = tuple(value)
        elif value is not None and type(value) not in (int, float, str, bool):
            return None
        fields.append((key, value))
    try:
        with np.errstate(over="raise", under="raise", invalid="raise"):
            gather, defaults, scale = observation_mapping(
                dim, config.get("indices"), config.get("defaultAngles"), config.get("scale"),
            )
    except (ValueError, TypeError, OverflowError, FloatingPointError):
        return None  # Keep the normal validation error and its timing.
    if gather is not None and gather.size == dim and np.array_equal(gather, np.arange(dim)):
        gather = None
    saved, fields = tuple(binding.items()), tuple(fields)
    processor = binding["processor"]

    def fill(current, data, action):
        if read is None or not native.observation_unchanged(current, saved, config, fields):
            return False
        values = read(data, action)
        if values is None:
            return False
        if gather is not None:
            values = values[gather]
        if defaults is not None:
            values -= defaults
        if scale is not None:
            values *= scale
        processor.set_data(values)
        return True

    # Retained snapshots must never change. The batch uses the spare only
    # when the previous consumer has released every reference to that array.
    from botlab.observations import (
        SET_DATA,
        SET_OUTPUT_DATA,
        ObservationProcessor,
    )

    cls = type(processor)
    if (gather is None and cls is ObservationProcessor
            and cls.set_data is SET_DATA and cls.set_output_data is SET_OUTPUT_DATA):
        fill.batch = (
            saved, config, fields, processor, SET_DATA, SET_OUTPUT_DATA,
            source, start, dim, _coefficients(defaults), _coefficients(scale),
            np.empty(dim, np.float32), np.empty(dim, np.float32), cls,
        )
    return fill
