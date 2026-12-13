"""Describe built-in operators for native dispatch, retaining live config guards."""

import sys

import numpy as np

from ..sdk._runtime_types import Frame
from ._observations import REGISTRY as OBSERVATIONS
from ._observations import ObservationProcessor
from ._processors._math import ClampProcessor, ClockProcessor, MathProcessor, VectorMathProcessor
from ._processors._model import ModelProcessor
from ._processors._motion_reference import MotionSampleProcessor, _MotionData
from ._processors._output import ActionHookProcessor, ControlMergeProcessor
from ._processors._parts import MuxProcessor, ReorderProcessor
from ._processors._pd import PDProcessor, _PDController
from ._processors._temporal import HistoryProcessor

_BUILTINS = {
    **OBSERVATIONS,
    "proc-clock": ClockProcessor,
    "proc-math": MathProcessor,
    "proc-vector-math": VectorMathProcessor,
    "proc-clamp": ClampProcessor,
    "proc-motion-sample": MotionSampleProcessor,
    "proc-reorder": ReorderProcessor,
    "proc-mux": MuxProcessor,
    "proc-history": HistoryProcessor,
    "proc-action-hook": ActionHookProcessor,
    "proc-pd": PDProcessor,
    "out-mujoco": ControlMergeProcessor,
    "model-onnx": ModelProcessor,
}


def _original(owner, *names):
    """Reject overrides already present when the plan is compiled."""
    cls = type(owner)
    for name in names:
        method = getattr(cls, name, None)
        if (name in vars(owner) or getattr(method, "__module__", None) != cls.__module__
                or hasattr(method, "__wrapped__")):
            return False
    return True


def _guards(owner, *names):
    return tuple((owner, name, getattr(owner, name)) for name in names)


def _arrays(dtype, *values):
    return all(type(x) is np.ndarray and x.dtype == dtype for x in values)


def _sizes(*values):
    # Plan.bind reads exact Python integers into Py_ssize_t.
    return all(type(x) is int and 0 < x <= sys.maxsize for x in values)


def describe(kind, processor):
    """Return the kernel and all assumptions it must recheck, or use compute()."""
    p = processor
    cls = type(p)
    if cls is not _BUILTINS.get(kind) or not _original(p, "compute"):
        return None
    names = extra = ()
    if cls is ObservationProcessor:
        params = ("observation",)
    elif cls is ModelProcessor:
        params = ("model",)  # The processor still runs its own session and diagnostics.
    elif cls is ClockProcessor:
        if p.uses_frame is not True or p._unit not in ("steps", "seconds"):
            return None
        names = ("_unit", "uses_frame")
        params = ("clock", "index" if p._unit == "steps" else "time", Frame)
    elif cls is MathProcessor:
        names = ("_scale", "_offset")
        if type(p._scale) is type(p._offset) is float:
            params = ("scalar", p._scale, p._offset)
        elif _arrays(np.float64, p._scale, p._offset):
            params = ("affine", p._scale, p._offset)
        else:
            return None
    elif cls is VectorMathProcessor:
        op = getattr(p, "_operation", None)
        if (type(op) is not str or op not in cls._OPERATIONS or p._apply is not cls._OPERATIONS[op]
                or not _sizes(p._left_dim, p._right_dim)):
            return None
        names = ("_operation", "_apply", "_left_dim", "_right_dim")
        params = ("vector", op, p._left_dim, p._right_dim)
    elif cls is ClampProcessor:
        if any(type(x) is not np.ndarray or x.dtype not in (np.float32, np.float64)
               for x in (p._min_values, p._max_values)):
            return None
        names = ("_min_values", "_max_values")
        params = ("clamp", p._min_values, p._max_values)
    elif cls is ReorderProcessor:
        if not _arrays(np.int64, p._indices) or not _sizes(p._input_dim):
            return None
        names = ("_indices", "_input_dim")
        params = ("reorder", p._indices, p._input_dim)
    elif cls is MuxProcessor:
        if type(p._offsets) is not list or any(type(x) is not int for x in p._offsets):
            return None
        names = ("_offsets",)
        params = ("mux", p._offsets)
    elif cls is MotionSampleProcessor:
        motion, columns = p._motion, p._columns
        if (
            p._interpolation != "nearest" or p._loop is not False
            or p._channel == "body_quaternion" or type(motion) is not _MotionData
            or type(columns) is not slice or columns.step is not None
            or type(motion.fps) is not float or not _sizes(motion.frame_count, columns.stop)
            or type(columns.start) is not int or not 0 <= columns.start < columns.stop
            or not _arrays(np.float32, p._frames) or not _original(p, "_frame_coordinate")
        ):
            return None
        names = ("_frames", "_columns", "_motion", "_interpolation", "_channel", "_loop",
                 "_frame_coordinate")
        extra = _guards(motion, "frame_count", "fps")
        params = ("motion", p._frames, motion.frame_count, motion.fps, columns.start, columns.stop)
    elif cls is HistoryProcessor:
        if (
            getattr(p, "_whole_ring", False) is not True or not _arrays(np.float32, p._ring)
            or not _sizes(p._item_size, p._source_buffer_size, p._sample_decimation)
            or (p._initial_fill_value is not None and not _arrays(np.float32, p._initial_fill_value))
            or not _original(p, "_fill_initial_history")
        ):
            return None
        names = ("_whole_ring", "_ring", "_initial_fill_value", "_item_size",
                 "_source_buffer_size", "_sample_decimation", "_fill_initial_history")
        params = ("history", np.ndarray, p._ring, p._initial_fill_value, p._item_size,
                  p._source_buffer_size, p._sample_decimation)
    elif cls is PDProcessor:
        c = p._controller
        if (
            p._pd_type != "position" or p._target_blend_steps != 0
            or p._kps_input_slot is not None or p._kds_input_slot is not None
            or type(c) is not _PDController or not _sizes(c._dof_count) or not _original(c, "compute")
            or not _original(p, "_compute_position", "_gain_input", "_position_target")
            or not _arrays(np.float32, p._target_dof_pos)
            or not _arrays(np.float64, c._kps64, c._kds64, c._effort_min64, c._effort_max64)
        ):
            return None
        names = ("_pd_type", "_controller", "_target_dof_pos", "_target_blend_steps",
                 "_kps_input_slot", "_kds_input_slot", "_compute_position", "_gain_input",
                 "_position_target")
        extra = _guards(c, "compute", "_dof_count", "_kps64", "_kds64", "_effort_min64",
                        "_effort_max64")
        params = ("pd", np.ndarray, p._target_dof_pos, c._dof_count, c._kps64, c._kds64,
                  c._effort_min64, c._effort_max64)
    elif cls is ActionHookProcessor:
        if p.run is not None or not _sizes(p._expected_length) or not _original(p, "_input"):
            return None
        names = ("run", "_expected_length", "_input")
        params = ("copy", p._expected_length)
    elif cls is ControlMergeProcessor:
        dims = p._input_dims
        if (type(dims) is not list or len(dims) != 1 or not _sizes(dims[0])
                or p._joint2motor_idx is not None):
            return None
        names = ("_joint2motor_idx", "_input_dims")
        params = ("copy", dims[0], dims)  # Also verify the list was not edited in place.
    else:
        return None
    return cls, cls.compute, np.ndarray, _guards(p, *names) + extra, params
