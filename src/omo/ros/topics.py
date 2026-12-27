"""Read-only listing of the active ROS graph's topics."""

from __future__ import annotations

import os
import time

from .._errors import AdapterError, OmoError
from .runtime import require_ros, ros_version

#: Give DDS a moment to report remote endpoints after the query node joins.
DISCOVERY_SECONDS = 0.25
_NODE_NAME = "omo_ros_topics"


def _sorted_topics(entries):
    """Validate graph rows and return them sorted by name with sorted types."""
    table: dict[str, set[str]] = {}
    for entry in entries:
        try:
            name, types = entry
        except (TypeError, ValueError) as error:
            raise AdapterError(f"ROS graph returned a malformed topic row: {entry!r}") from error
        if (not isinstance(name, str) or not name.startswith("/")
                or any(char.isspace() for char in name)):
            raise AdapterError(f"ROS graph returned an invalid topic name: {name!r}")
        if (not isinstance(types, (list, tuple))
                or any(not isinstance(kind, str) or not kind or any(char.isspace() for char in kind)
                       for kind in types)):
            raise AdapterError(f"ROS graph returned invalid types for {name}: {types!r}")
        table.setdefault(name, set()).update(types)
    return [{"name": name, "types": sorted(table[name])} for name in sorted(table)]


def _ros2_topics(rclpy):
    if not rclpy.ok():
        raise OmoError("ROS 2 is not initialized in this OMO service")
    node = None
    try:
        node = rclpy.create_node(_NODE_NAME, use_global_arguments=False)
        if DISCOVERY_SECONDS > 0:
            time.sleep(DISCOVERY_SECONDS)
        return node.get_topic_names_and_types()
    except OmoError:
        raise
    except Exception as error:
        raise AdapterError(f"ROS 2 topic query failed: {error}") from error
    finally:
        if node is not None:
            node.destroy_node()


def _ros1_topics():
    from .ros1_graph import Ros1Graph

    graph = Ros1Graph("/omo_ros_topics")
    try:
        return graph.topic_names_and_types()
    finally:
        graph.close_graph()


def list_topics() -> dict:
    """Query the active ROS graph without creating publishers or writing topics."""
    ros = require_ros()
    version = ros_version()
    if version == 2:
        rows = _ros2_topics(ros)
    else:
        rows = _ros1_topics()
    return {
        "ros_version": version,
        "ros": os.environ.get("ROS_DISTRO") or None,
        "topics": _sorted_topics(rows),
    }
