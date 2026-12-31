"""Run each eligible ONNX Runtime CPU session before the first timed step.

The first inference of a run is slower than the ones after it: ONNX Runtime sets
up process-wide and per-session state on its first ``run``. A warmup absorbs
that before ``ready``, on a private binding over the same session, with zeroed
inputs of the model's static shapes. The controller's bindings do not exist yet,
and a warmup never reaches the graph: no step, recurrent state, decimation
counter, observer or timing listener sees it. Nothing here steps the policy or
writes a device. Explicit opt-in only, ``OMO_POLICY_WARMUP=1``; off by default.
"""

from __future__ import annotations

import os
import select
from time import perf_counter

from .._errors import OmoError

SETTING = "OMO_POLICY_WARMUP"
#: One run takes the first-call cost; the next shows what a warm run costs.
RUNS = 2
#: Startup delay the warmup may add before it stops, checked between sessions:
#: one slow session can exceed it. The sender allows 60 s for the whole handshake.
BUDGET_S = 2.0
CPU = "CPUExecutionProvider"
_OFF = ("", "0", "off", "false")
_ON = ("1", "on", "true")
_ORDER = ("skipped", "warmed", "deadline", "cancelled", "failed")


def enabled(environ=None) -> bool:
    """``True`` only for an explicit opt-in. Unset, empty or off keeps the warmup closed.

    Anything else is refused, as ``OMO_ORT_CPU_OPT`` is: a misspelt setting must
    not quietly leave the first frame cold.
    """
    raw = (os.environ if environ is None else environ).get(SETTING)
    if raw is None:
        return False
    value = raw.strip().lower()
    if value in _OFF:
        return False
    if value in _ON:
        return True
    raise OmoError(f"{SETTING} must be 0 or 1, got {raw!r}")


def _confirm(session):
    """``(reason, shapes)``: why the warmup must skip ``session``, or what it may bind.

    Only botlab's own ONNX Runtime binding types qualify, exactly: a subclass or a
    lookalike with the same methods may be a device backend whose ``run`` moves
    hardware or keeps state between calls. The live session must be CPU-only, and
    every input needs a static shape, so a zeroed binding can be made without
    guessing at what the policy will feed.
    """
    from botlab._runtime._processors._ort_binding import _OrtSession
    from botlab.inference import OnnxRuntimeSession

    if type(session) not in (_OrtSession, OnnxRuntimeSession):
        return f"unsupported session type {type(session).__name__}", None
    try:
        providers = list(session.get_providers())
        shapes = {port.name: tuple(port.shape) for port in session.get_inputs()}
    except RuntimeError as exc:  # botlab's binding, once closed
        return f"session is closed: {exc}", None
    if providers != [CPU]:
        return f"not CPU-only: {providers}", None
    for name, shape in shapes.items():
        if not all(type(dim) is int and dim > 0 for dim in shape):
            return f"input {name!r} has no static shape {list(shape)}", None
    from onnxruntime import InferenceSession

    from .warmup_graph import deterministic

    bound = session._bound if type(session) is OnnxRuntimeSession else session
    if type(bound) is not _OrtSession or type(bound._session) is not InferenceSession:
        return "unsupported ONNX session wrapper", None
    if not deterministic(getattr(bound._session, "_model_bytes", None)):
        return "cannot verify a deterministic, stateless CPU graph", None
    return None, shapes


def _ms(seconds):
    return round(seconds * 1000, 4)


def _warm(session, clock):
    """The record for one session. Its own ``Exception`` stays here: the policy then
    takes its first step cold, as it would have without a warmup."""
    reason, shapes = _confirm(session)
    if reason is not None:
        return {"status": "skipped", "reason": reason}
    try:
        began = clock()
        # A private IOBinding and zeroed buffers of the static shapes. The session
        # is shared; nothing the controller binds or reads is touched. ``bound``
        # goes with this frame: that is the whole of the cleanup.
        bound = session.bind({})
        bind_ms = _ms(clock() - began)
        runs = []
        for _ in range(RUNS):
            began = clock()
            bound.run()
            runs.append(_ms(clock() - began))
    except Exception as exc:
        return {"status": "failed", "reason": f"{type(exc).__name__}: {exc}"}
    return {"status": "warmed", "shapes": {name: list(shape) for name, shape in shapes.items()},
            "bind_ms": bind_ms, "run_ms": runs}


def _waiting(channel):
    """Whether the sender is still waiting for ``ready``.

    Nothing may arrive on the control channel before then, so anything readable
    is its EOF: the handshake was cancelled. The step loop owns the socket after
    this; the warmup only stops adding to the delay, and reads nothing from it.
    """
    return channel is None or not select.select([channel], [], [], 0)[0]


def run(pool, *, channel=None, clock=perf_counter, budget_s=BUDGET_S):
    """The record of one warmup: per session, and the startup time it added.

    Never raises for a session's own sake. ``Exception`` from a bind or a run is
    that session's ``failed``, and the policy takes its first step cold, as it
    would have without the warmup. ``cancelled`` and ``deadline`` stop before the
    next session. The caller sends the record with ``ready``.
    """
    began = clock()
    until = began + budget_s
    sessions = {}
    try:
        keys = list(pool.session_info())
    except Exception as exc:
        return {"status": "failed", "reason": f"cannot list sessions: {exc}", "runs": RUNS,
                "total_ms": _ms(clock() - began), "sessions": sessions}
    stop = None  # (status, reason) for every session from the one that was due
    for key in keys:
        if stop is None:
            if not _waiting(channel):
                stop = ("cancelled", "the sender stopped waiting for ready")
            elif clock() > until:
                stop = ("deadline", f"stopped at the {budget_s:g} s budget")
            else:
                sessions[key] = _warm(pool.peek(key), clock)
                continue
        sessions[key] = {"status": stop[0], "reason": stop[1]}
    overall = max((item["status"] for item in sessions.values()), key=_ORDER.index, default="skipped")
    record = {"status": overall, "runs": RUNS, "total_ms": _ms(clock() - began), "sessions": sessions}
    if stop is not None:
        record["reason"] = stop[1]
    return record
