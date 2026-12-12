"""``omo wire sim PROJECT`` — the MuJoCo adapter behind a byte stream instead
of ROS 2. Run it where the physics should run; ``omo wire host`` on the same
project drives it, from another process or another machine. Needs no ROS 2.
"""

from __future__ import annotations

from ..sim.node import FRAME, PERIOD, SimNode
from .bus import WireBus

#: How a run is paced, as the terminal says it.
PACING = {
    PERIOD: "one control period per period timer, in real time",
    FRAME: "one control period per control frame, in lockstep",
}


def run(
    project,
    *,
    address: tuple[str, int] = ("127.0.0.1", 0),
    pace: str = PERIOD,
    target_id: str = "sim",
) -> int:
    """Publish the simulated robot's state until interrupted. A host that
    goes is not the end: the next one is waited for."""
    from ..botlab_project import CompiledProject

    compiled = CompiledProject(project)
    bus = WireBus()
    bus.listen(*address)
    try:
        sim = SimNode(bus, compiled, target_id=target_id, pace=pace)
        print(
            f"{compiled.name}: {len(sim.adapter.joints)} joints "
            f"({', '.join(sim.adapter.joints)}), control period {sim.period * 1000:g} ms"
        )
        print(f"waiting for a host on {address[0]}:{bus.port}; {PACING[pace]}")
        bus.spin_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bus.close()
        compiled.close()
    return 0
