"""``omo ros sim PROJECT`` — the MuJoCo adapter as a ROS 2 node. Run it where
the physics should run; ``omo ros host`` on the same project drives it.
"""

from __future__ import annotations

from ..bus import COMMAND, INFO, RECEIPT, RESET, STATE
from .bus import RosBus, require_ros


def run(project, *, namespace: str = "/omo", target_id: str = "sim") -> int:
    """Publish the simulated robot's state until interrupted."""
    from ..botlab_project import CompiledProject
    from ..sim.node import SimNode

    rclpy = require_ros()
    from rclpy.node import Node

    compiled = CompiledProject(project)
    rclpy.init()
    node = Node("omo_sim")
    try:
        bus = RosBus(node, namespace, publish=(INFO, STATE, RECEIPT))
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
        node.destroy_node()
        rclpy.try_shutdown()
        compiled.close()
    return 0
