"""Fast readers for validated simulation coordinates and measured inputs.

No sensor data or previous outputs are cached. Unsupported configurations
and changes to an existing binding use the regular reader of botlab-python,
which this module defers to. The readers read one state the caller supplies
(``Observations.fill``): a whole-model ``qpos`` / ``qvel``, addressed through
the offsets a binding carries.
"""

import operator

import numpy as np
from botlab.observations import observation_mapping, projected_gravity_from_quaternion


def _slice(field, start, width):
    span = slice(start, start + width)

    def read(data, _action):
        return getattr(data, field)[span].astype(np.float32)

    return read


def _matches(mapping, expected):
    """Whether a binding's live dict still holds the saved items, by identity: ``0.0`` and
    ``-0.0`` compare equal, so equality would miss a changed value. A list must hold the
    same objects, element by element."""
    if type(mapping) is not dict or type(expected) is not tuple or len(mapping) != len(expected):
        return False
    for (key, value), item in zip(mapping.items(), expected):
        if type(item) is not tuple or len(item) != 2 or item[0] is not key:
            return False
        saved = item[1]
        if saved is value:
            continue
        if type(value) is not list or type(saved) is not tuple or len(value) != len(saved):
            return False
        if any(a is not b for a, b in zip(value, saved)):
            return False
    return True


_same_object = operator.is_


def _saved(mapping, *, lists_as_tuples=False) -> tuple:
    """A binding's dict, or its config, as it is when a reader is prepared: the items
    :func:`_matches` reads — a list as itself in a binding, as the tuple it was checked to be
    in a config, whose elements are followed — and beside them what tells the usual case,
    nothing replaced and nothing moved, without a Python-level turn per item."""
    keys, values, lists, items = [], [], [], []
    for key, value in mapping.items():
        keys.append(key)
        values.append(value)
        if type(value) is list and lists_as_tuples:
            lists.append((value, tuple(value)))
            items.append((key, tuple(value)))
        else:
            items.append((key, value))
    return tuple(items), tuple(keys), tuple(values), tuple(lists)


def _same(mapping, saved) -> bool:
    """Whether ``mapping`` is still the dict :func:`_saved` read: every verdict of
    :func:`_matches`, read at C speed while every object is where it was."""
    items, keys, values, lists = saved
    if type(mapping) is not dict or len(mapping) != len(keys):
        return False
    if not (all(map(_same_object, mapping, keys)) and all(map(_same_object, mapping.values(), values))):
        return _matches(mapping, items)  # something was replaced or moved: item by item
    for value, copy in lists:
        if len(value) != len(copy) or not all(map(_same_object, value, copy)):
            return False
    return True


def _unchanged(binding, saved, config, fields):
    return _same(binding, saved) and _same(config, fields)


def prepare_reader(binding, model, roots, *, measured=False):
    """Resolve static addresses once. Return None for the general reader."""
    if type(binding) is not dict:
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
        dim = 7 if kind == "obs-imu" else 3
        read = None
    elif kind == "obs-dof-pos" and (free or measured):
        start = p + (7 if free else 0)
        if dim > model.nq - start:
            return None
        read = _slice("qpos", start, dim)
    elif kind == "obs-dof-vel" and (free or measured):
        start = v + (6 if free else 0)
        if dim > model.nv - start:
            return None
        read = _slice("qvel", start, dim)
    elif kind == "obs-base-ang-vel" and free and config.get("rootAngularVelocityFrame") == "body":
        dim = 3
        read = _slice("qvel", v + 3, dim)
    elif kind == "obs-base-height" and free:
        dim = 1
        read = _slice("qpos", p + 2, dim)
    elif kind == "obs-projected-gravity" and free:
        dim = 3
        def read(data, action):
            return projected_gravity_from_quaternion(data.qpos[p + 3:p + 7].astype(np.float32))
    elif kind == "obs-actions":
        # Single-robot plans also carry an owner. Both fast paths decline
        # action mappings so the SDK can select the owner's vector for groups.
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
    saved, fields = _saved(binding), _saved(config, lists_as_tuples=True)
    processor = binding["processor"]

    def fill(current, data, action):
        if read is None or not _unchanged(current, saved, config, fields):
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

    return fill
