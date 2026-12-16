"""OMO's C++ control kernel, attached to botlab-python's plan executor.

The native runtime behind ``botlab`` executes a project's control graph with
Python processors. OMO's C++17 kernel (``omo/native``) runs the same graph
faster. It used to reach into the processors to learn what a step computes;
botlab-python now publishes that as data — the plan description
(:mod:`botlab._runtime._plan_description`, a versioned contract its own tests
lock) — and takes alternative executors, *plan kernels*, through
``register_plan_kernel``. This module is that kernel: it translates each
described step into the operation record the extension's ``Plan`` takes and
hands the compiled plan over.

What the kernel does with a plan is what it always did:

- a step whose operation it knows runs in C++; anything else in the plan
  (an ONNX node, a Python ``compute()`` node, a configuration the description
  does not cover) runs its Python processor, in the same loop;
- before it trusts a step's operation it rechecks the live preconditions the
  description names (``PlanGuard``); a step that stopped matching runs its
  own ``compute`` for that step — nothing before it is replayed;
- a step asked for its trace (``execution_data``) runs in Python, recorded.

Whether a plan is accelerated is never a guess: ``executor.kernel`` says so
and, when not, why. :func:`omo._kernel.plan_reports` collects that for a
session, and a caller that requires the kernel fails on anything less.
"""
from __future__ import annotations

import weakref

import numpy as np
from botlab._runtime._executor import PlanKernelUnsupported
from botlab._runtime._plan_description import (
    PLAN_DESCRIPTION_VERSION,
    AffineOp,
    ClampOp,
    ClockOp,
    HistoryOp,
    ModelOp,
    MotionSampleOp,
    MuxOp,
    ObservationOp,
    PassthroughOp,
    PositionPdOp,
    ReorderOp,
    ScalarOp,
    VectorMathOp,
)


def _operation(step):
    """The extension's operation record for one described step: the processor
    class, its ``compute``, the array type the operations read, the live
    preconditions and the operation's parameters."""
    op = step.operation
    if op is None:
        return None  # not a static built-in: the step keeps its Python compute
    if isinstance(op, ObservationOp):
        params = ("observation",)
    elif isinstance(op, ModelOp):
        # The processor still runs its own session and diagnostics.
        params = ("model",)
    elif isinstance(op, ClockOp):
        params = ("clock", "index" if op.unit == "steps" else "time", op.frame_type)
    elif isinstance(op, ScalarOp):
        params = ("scalar", op.scale, op.offset)
    elif isinstance(op, AffineOp):
        params = ("affine", op.scale, op.offset)
    elif isinstance(op, VectorMathOp):
        params = ("vector", op.operation, op.left_dim, op.right_dim)
    elif isinstance(op, ClampOp):
        params = ("clamp", op.minimum, op.maximum)
    elif isinstance(op, ReorderOp):
        params = ("reorder", op.indices, op.input_dim)
    elif isinstance(op, MuxOp):
        params = ("mux", list(op.offsets))
    elif isinstance(op, MotionSampleOp):
        params = ("motion", op.frames, op.frame_count, op.fps, op.column_start, op.column_stop)
    elif isinstance(op, HistoryOp):
        params = ("history", np.ndarray, op.ring, op.initial_fill_value, op.item_size,
                  op.source_buffer_size, op.sample_decimation)
    elif isinstance(op, PositionPdOp):
        params = ("pd", np.ndarray, op.target_dof_pos, op.dof_count, op.kps, op.kds,
                  op.effort_min, op.effort_max)
    elif isinstance(op, PassthroughOp):
        # A control merge is checked against its slot widths, as the processor
        # was initialised with them; an action hook has the one.
        params = ("copy", op.length, list(op.input_dims)) if op.input_dims else ("copy", op.length)
    else:
        raise PlanKernelUnsupported(
            f"a plan description of version {PLAN_DESCRIPTION_VERSION} carries an operation "
            f"this kernel does not know: {type(op).__name__}"
        )
    return (
        step.processor_class, step.compute, np.ndarray,
        tuple((guard.owner, guard.attribute, guard.expected) for guard in step.guards),
        params,
    )


class NativePlan:
    """The extension's plan, in the shape botlab-python's executor runs it:
    ``run(frame, execution_data)`` with the contract of ``PlanExecutor.step``."""

    def __init__(self, plan):
        self._plan = plan

    def run(self, frame=None, execution_data=None):
        if self._plan is None:
            raise RuntimeError("the native plan was disposed")
        return self._plan.run(frame, execution_data)

    @property
    def stats(self):
        """Dispatch counts of the last successful step — ``steps`` compiled,
        ``native`` run in C++, ``model`` handed to the ONNX processor,
        ``fallback`` run by a Python processor — or ``None`` once disposed."""
        return None if self._plan is None else dict(self._plan.stats)

    def dispose(self):
        self._plan = None


class NativeKernel:
    """``kernel.compile(description) -> runner``, as ``register_plan_kernel`` takes."""

    name = "omo-native"

    def __init__(self, extension):
        self._extension = extension
        # ``(weak reference to a description, weak reference to its runner)``
        # by description identity: ``PlanExecutor.kernel.description`` is
        # public, the runner it runs is not. Both references are weak: the
        # registry never keeps a compiled plan or its processors alive.
        self._runners = {}

    def compile(self, description):
        if description.version != PLAN_DESCRIPTION_VERSION:
            raise PlanKernelUnsupported(
                f"plan description version {description.version}, "
                f"this kernel was written for {PLAN_DESCRIPTION_VERSION}"
            )
        self._prune()
        steps = tuple(
            (step.node_id, step.kind, step.processor,
             tuple((link.source.processor, link.source_slot, link.target_slot) for link in step.links),
             [None] * step.input_slots)
            for step in description.steps
        )
        plan = NativePlan(self._extension.Plan(steps, tuple(map(_operation, description.steps))))
        self._runners[id(description)] = (weakref.ref(description), weakref.ref(plan))
        return plan

    def runner(self, description):
        """The live runner compiled from this very ``description``, or ``None``."""
        self._prune()
        entry = self._runners.get(id(description))
        if entry is None or entry[0]() is not description:
            return None
        runner = entry[1]()
        if runner is None or runner._plan is None:
            del self._runners[id(description)]
            return None
        return runner

    def _prune(self):
        for key, (description, plan) in list(self._runners.items()):
            if description() is None or plan() is None:
                del self._runners[key]
