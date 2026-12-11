"""``omo ros serve`` — the device's OMO service for the full-controller HIL:
the relay's byte stream, and the control host's runs managed on it.

The user's browser opens one byte pipe to this device, and the pipe ends
here. Its bus frames go between the host's ROS 2 topics and the stream as
``omo ros relay`` carries them. Its management frames — what is deployed on
the device, a run started or stopped, what it printed — are answered here by
:class:`omo.manage.Keeper`, and none of them reaches the graph. The control
host runs as this service's own process, on the project the page deployed
and in this service's own environment: whatever ROS domain, namespace and
localhost-only setting the service was started with are the host's.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

from ..bus import COMMAND, INFO, RECEIPT, RESET, STATE
from ..manage import Keeper
from ..wire.bus import WireBus
from ..wire.relay import Relay
from .bus import RosBus, require_ros

#: Where deployments and run records go when no root is given.
DEFAULT_ROOT = Path("~/.omo/serve")


def run(
    address: tuple[str, int],
    root: Path | None = None,
    *,
    namespace: str = "/omo",
    timeout: float = 5.0,
) -> int:
    """Carry bus frames between the node's topics and one stream waited for
    on ``address``, and answer management on the same stream. Ends on an
    interrupt — a run that is going is ended first."""
    rclpy = require_ros()
    from rclpy.node import Node

    root = Path(root).expanduser() if root is not None else DEFAULT_ROOT.expanduser()
    wire = WireBus()
    wire.listen(*address)
    print(f"waiting for the adapter on {address[0]}:{wire.port}")
    rclpy.init()
    node = Node("omo_serve")
    keeper = None
    try:
        bus = RosBus(node, namespace, publish=(INFO, STATE, RECEIPT))
        print(
            f"publishes {bus.name(INFO)}, {bus.name(STATE)} and {bus.name(RECEIPT)}; "
            f"takes {bus.name(COMMAND)} and {bus.name(RESET)}"
        )
        keeper = Keeper(wire, root, ros=os.environ.get("ROS_DISTRO"), namespace=namespace, timeout=timeout)
        keeper.start()
        print(f"deployments and run records under {root}; managed over the same stream")
        sys.stdout.flush()
        Relay(bus, wire).spin_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if keeper is not None:
            keeper.close()
        node.destroy_node()
        rclpy.try_shutdown()
        wire.close()
    return 0
