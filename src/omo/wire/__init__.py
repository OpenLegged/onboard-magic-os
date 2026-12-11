"""The chain over one byte stream, where ROS 2 is not: the same nodes as
everywhere else, on :class:`omo.wire.bus.WireBus`. Host and simulated robot
run on it in two processes, on one machine or through a tunnel, without
ROS 2 (2026-12-11); :mod:`omo.ros.relay` joins the stream to a ROS 2 graph.

Nothing here knows about a specific robot.
"""

from __future__ import annotations

from .bus import MAX_FRAME, ON_CONNECT, WireBus, decode, encode

__all__ = ["MAX_FRAME", "ON_CONNECT", "WireBus", "decode", "encode"]
