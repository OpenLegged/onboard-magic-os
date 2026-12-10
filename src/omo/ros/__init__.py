"""ROS 2 node shells. The node logic lives outside this package, on a
:class:`omo.bus.Bus`; here is only the ``rclpy`` bus and the entry point of
the node that runs alone. Written on a machine without ROS 2: on Humble, on a
real board, the bus has run with a stand-in for the adapter (2026-12-10) and
the two commands against each other (2026-12-11); neither has met a real
robot's adapter there yet.

The messages are JSON on ``std_msgs/String`` for now. That is the first
transport, to be replaced by ``omo_msgs``; only ``omo.transport`` knows the
JSON, so the replacement will not reach this package's callers.
"""
