"""The C++ extension: who loads it, and how its control kernel is attached.

``native`` is the compiled extension (``omo._native``) or ``None`` on a board
where it was not built — an unbuilt wheel is portable and its Python paths
are complete. :func:`install` gives the control-graph half of it to
botlab-python's plan executor as a *plan kernel* (:mod:`omo._plan_kernel`);
the simulation service and the wire use the rest directly.
"""
from importlib import import_module

from ._errors import OmoError

try:
    native = import_module("._native", __package__)
except ModuleNotFoundError as error:
    # An unbuilt wheel is portable. A broken dependency is an installation error.
    if error.name != f"{__package__}._native":
        raise
    native = None

#: Set to ``1`` to make every project OMO opens fail unless the C++ kernel
#: runs each of its control plans; unset or ``0`` keeps the Python paths.
REQUIRE_ENV = "OMO_REQUIRE_NATIVE_KERNEL"

_kernel = None


def required(environ=None) -> bool:
    """Whether the caller requires the native kernel, from ``REQUIRE_ENV``."""
    import os

    value = (os.environ if environ is None else environ).get(REQUIRE_ENV, "")
    if value not in ("", "0", "1"):
        raise OmoError(f"{REQUIRE_ENV} must be 0 or 1, not {value!r}")
    return value == "1"


def install():
    """Attach the control kernel to botlab-python's plan executor, once per process.

    Plans compiled afterwards are handed to it. Without the extension there is
    nothing to attach: ``None`` comes back, whatever is registered stays, and
    botlab-python's own executor runs the plans ("no plan kernel registered").
    """
    global _kernel
    from botlab._runtime._executor import register_plan_kernel

    if native is None:
        return None
    if _kernel is None:
        from ._plan_kernel import NativeKernel

        _kernel = NativeKernel(native)
    register_plan_kernel(_kernel)
    return _kernel


def plan_reports(session) -> list[dict]:
    """One report per compiled plan of a botlab-python session: whether the
    kernel runs it (``accelerated``), why not (``reason``), the steps it
    leaves to a Python processor even when it does (``python``: node id to
    reason) and the dispatch counts of the last step (``stats``). Nothing
    here guesses: it reads ``executor.kernel`` and the plan description
    botlab-python published."""
    compiled = session.compiled_plans()
    if not compiled:
        return []
    from botlab._runtime._executor import registered_plan_kernel

    kernel = registered_plan_kernel()
    reports = []
    for plan in compiled:
        binding = plan["executor"].kernel
        runner = (kernel.runner(binding.description)
                  if kernel is not None and binding.description is not None else None)
        reports.append({
            "robot_id": plan["robot_id"],
            "accelerated": binding.accelerated,
            "reason": binding.reason,
            "python": {} if binding.description is None else binding.description.unsupported(),
            "stats": None if runner is None else runner.stats,
        })
    return reports


def check(session, *, require_native: bool) -> list[dict]:
    """:func:`plan_reports`, after refusing a session that needs the kernel
    and does not have it on every plan. The refusal names every plan that
    stays on Python and why."""
    reports = plan_reports(session)
    if not require_native:
        return reports
    problems = []
    if native is None:
        problems.append("the C++ kernel is not built (python -m omo._build_native)")
    for report in reports:
        if not report["accelerated"]:
            whose = "the control plan" if report["robot_id"] is None else f"the plan of {report['robot_id']}"
            problems.append(f"{whose} runs on Python: {report['reason']}")
    if problems:
        raise OmoError("the native kernel is required: " + "; ".join(problems))
    return reports
