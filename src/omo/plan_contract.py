"""Target capabilities for the public BotLab plan, independent of kernel placement."""

from __future__ import annotations

from functools import lru_cache

from botlab.control_plan import POLICY_CONTROLLER_PLAN_VERSION, SIMULATION_ENGINE_ABI_VERSION

from ._errors import AdapterError
from ._pin import BOTLAB_COMMIT
from .real.measurements import _MEASURED, _requires_simulation

# The browser SDK and the installed runtime use the same botlab-python revision.
SDK_REVISION = BOTLAB_COMMIT


@lru_cache(maxsize=1)
def _static_nodes():
    # The gateway can also run without the simulation extras. Never advertise
    # graph support in that configuration. Model and device checks still apply.
    try:
        from botlab.control_plan import build_registry
        return tuple(sorted(set(build_registry()) - {"proc-python"}))
    except ImportError:
        return ()


def capabilities():
    nodes = _static_nodes()
    return {
        "sdk_revision": SDK_REVISION,
        "version": POLICY_CONTROLLER_PLAN_VERSION,
        "abi": SIMULATION_ENGINE_ABI_VERSION,
        "observation_scope": "scene-v1",
        "hil": {"nodes": list(nodes), "custom_controller": True, "scene_effects": True,
                "controller_groups": True},
        "real": {"nodes": [n for n in nodes if not n.startswith("obs-") or n in _MEASURED],
                 "custom_controller": False, "scene_effects": False, "controller_groups": False},
    }


def require_target(document: dict, target: str) -> None:
    """Check the actual graph, never the names a client claims to need."""
    controller = document["compiledController"]
    plan = controller["plan"]
    runtime = controller["runtime"]
    caps = capabilities()
    if controller["version"] != caps["version"] or runtime["abi"] != caps["abi"]:
        raise AdapterError("Unsupported Control Plan version or ABI")
    profile = caps[target]
    if "controllers" in plan and not profile["controller_groups"]:
        raise AdapterError(f"Controller groups are unavailable on {target}")
    nodes = [node for graph in plan.get("controllers", [plan]) for node in graph["nodes"]]
    missing = {node["type"] for node in nodes}.difference(profile["nodes"])
    if target == "real":
        missing.update(node["type"] for node in nodes if node["type"].startswith("obs-")
                       and _requires_simulation({"type": node["type"], "data": node.get("data", {})}))
    if missing:
        raise AdapterError(f"Unsupported {target} Control Plan nodes: {', '.join(sorted(missing))}")
