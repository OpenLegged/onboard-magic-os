"""``omo ros sim PROJECT`` — the MuJoCo adapter as a ROS node. Run it where
the physics should run; ``omo ros host`` on the same project drives it.
"""

from __future__ import annotations

from ..bus import COMMAND, RECEIPT, RESET, STATE
from .bus import require_ros, simulation_bus


def run(project, *, namespace: str = "/omo", target_id: str = "sim") -> int:
    """Publish the simulated robot's state until interrupted."""
    from ..botlab_project import CompiledProject
    from ..sim.node import SimNode

    require_ros()
    compiled = CompiledProject(project)
    try:
        with simulation_bus("omo_sim", namespace) as bus:
            sim = SimNode(bus, compiled, target_id=target_id)
            print(
                f"{compiled.name}: {len(sim.adapter.joints)} joints "
                f"({', '.join(sim.adapter.joints)}), control period {sim.period * 1000:g} ms"
            )
            print(
                f"publishes {bus.name(STATE)} and {bus.name(RECEIPT)}; "
                f"takes {bus.name(COMMAND)} and {bus.name(RESET)}"
            )
            bus.spin_forever()
    except KeyboardInterrupt:
        pass
    finally:
        compiled.close()
    return 0
