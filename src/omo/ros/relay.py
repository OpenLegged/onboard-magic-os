"""``omo ros relay`` — between the host's ROS topics and one byte stream.
The controller is a node on this machine's graph (``omo ros host``); the
simulated robot is on the other end of the stream — in the user's browser,
or behind ``omo wire sim`` on the user's computer, through a tunnel — and
to the host it is an adapter like any other.
"""

from __future__ import annotations

from ..bus import COMMAND, INFO, RECEIPT, RESET, STATE
from ..wire.bus import WireBus
from ..wire.relay import Relay
from .bus import require_ros, simulation_bus


def run(address: tuple[str, int], *, listen: bool, namespace: str = "/omo") -> int:
    """Carry each message as it was, between the node's topics and one
    stream: waited for on ``address``, or dialed there. Ends on an interrupt,
    or when a dialed stream is gone."""
    require_ros()
    wire = WireBus()
    if listen:
        wire.listen(*address)
        print(f"waiting for the adapter on {address[0]}:{wire.port}")
    else:
        wire.dial(*address)
        print(f"adapter: {address[0]}:{address[1]}")
    try:
        with simulation_bus("omo_relay", namespace) as bus:
            print(
                f"publishes {bus.name(INFO)}, {bus.name(STATE)} and {bus.name(RECEIPT)}; "
                f"takes {bus.name(COMMAND)} and {bus.name(RESET)}"
            )
            Relay(bus, wire).spin_forever()
    except KeyboardInterrupt:
        pass
    finally:
        wire.close()
    if wire.gone is not None:
        print(f"the adapter is gone: {wire.gone}")
    return 0
