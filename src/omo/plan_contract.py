"""Target capabilities for the public BotLab plan, independent of kernel placement."""

from __future__ import annotations

from functools import lru_cache
from importlib.util import find_spec

from botlab._contract import SUPPORTED_NODE_TYPES
from botlab.control_plan import POLICY_CONTROLLER_PLAN_VERSION, SIMULATION_ENGINE_ABI_VERSION

from ._errors import AdapterError
from ._pin import BOTLAB_COMMIT
from .real.measurements import _MEASURED, _requires_simulation

# The browser SDK and the installed runtime use the same botlab-python revision.
SDK_REVISION = BOTLAB_COMMIT


@lru_cache(maxsize=1)
def _static_nodes():
    # Loading the processor registry would compile Numba kernels on the management
    # thread. Use the pinned SDK's node list, checked against the registry in tests.
    # A gateway without simulation extras still has no graph support.
    if find_spec("numpy") is None or find_spec("mujoco") is None:
        return ()
    return tuple(sorted(SUPPORTED_NODE_TYPES - {"proc-python"}))


def capabilities():
    nodes = _static_nodes()
    optional = [n for n in nodes if n.startswith("obs-") and n not in _MEASURED]
    return {
        "sdk_revision": SDK_REVISION,
        "version": POLICY_CONTROLLER_PLAN_VERSION,
        "abi": SIMULATION_ENGINE_ABI_VERSION,
        "observation_scope": "scene-v1",
        "hil": {"nodes": list(nodes), "custom_controller": True, "scene_effects": True,
                "controller_groups": True},
        "real": {"nodes": [n for n in nodes if n not in optional],
                 "optional_metric_nodes": optional,
                 "custom_controller": False, "scene_effects": False, "controller_groups": False},
    }


def _metric_only_ids(plan):
    """Find branches the measured runtime can drop via available_metrics()."""
    parents = {}
    for edge in plan.get("edges", ()):
        parents.setdefault(edge["target"], []).append(edge["source"])

    def upstream(roots):
        pending = list(roots)
        seen = set()
        while pending:
            node_id = pending.pop()
            if node_id not in seen:
                seen.add(node_id)
                pending.extend(parents.get(node_id, ()))
        return seen

    # The executor also connects signal senders to receivers by label. Treat
    # every sender as required so implicit edges cannot hide a control input.
    required = {value for key, value in plan.get("output", {}).items() if key.endswith("NodeId")}
    required.update(node["id"] for node in plan["nodes"] if node["type"].startswith("out-")
                    or node["type"] in ("proc-action-hook", "proc-signal-send"))
    return upstream(spec["nodeId"] for spec in plan["metrics"].values()) - upstream(required)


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
    if target == "real" and plan.get("metrics"):
        optional = _metric_only_ids(plan)
        nodes = [node for node in nodes if node["type"] not in profile["optional_metric_nodes"]
                 or node["id"] not in optional]
    missing = {node["type"] for node in nodes}.difference(profile["nodes"])
    if target == "real":
        missing.update(node["type"] for node in nodes if node["type"].startswith("obs-")
                       and _requires_simulation({"type": node["type"], "data": node.get("data", {})}))
    if missing:
        raise AdapterError(f"Unsupported {target} Control Plan nodes: {', '.join(sorted(missing))}")
