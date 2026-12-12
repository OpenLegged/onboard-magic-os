"""ROS 2 node shells. The node logic lives outside this package, on a
:class:`omo.bus.Bus`; here are only the ``rclpy`` bus and three entry
points: the node that runs alone, the relay onto a byte stream, and the
device's service for the full-controller HIL — that relay, with the control
host's runs managed on the same stream (:mod:`omo.manage`). Written on a
machine without ROS 2: on Humble, on a real board, the bus has run with a
stand-in for the adapter (2026-12-10), the two commands against each other
and — the relay between them — with the simulated robot on another machine
(2026-12-11); none has met a real robot's adapter there yet.

The messages are JSON on ``std_msgs/String`` for now. That is the first
transport, to be replaced by ``omo_msgs``; only ``omo.transport`` knows the
JSON, so the replacement will not reach this package's callers.
"""
