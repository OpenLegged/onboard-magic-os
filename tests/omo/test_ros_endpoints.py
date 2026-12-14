"""Discovery and cleanup on the ROS path shared by paired HIL and device I/O."""

import sys
from unittest.mock import Mock

import pytest

from omo.ros.endpoints import RosEndpoints
from tests.omo.test_ros import stand_in


def test_discovery_is_bounded_cancellable_and_never_publishes():
    publisher = Mock()
    publisher.get_subscription_count.return_value = 0
    assert not RosEndpoints.wait_for_receiver(publisher, 0)
    assert not RosEndpoints.wait_for_receiver(publisher, 1, active=lambda: False)
    publisher.get_subscription_count.side_effect = [0, 1]
    assert RosEndpoints.wait_for_receiver(publisher, 1)
    publisher.publish.assert_not_called()


@pytest.mark.parametrize("failed", [True, False])
def test_endpoints_release_executor_once_and_leave_node_to_caller(monkeypatch, failed):
    node = stand_in(monkeypatch)()
    executor = Mock()
    monkeypatch.setattr(sys.modules["rclpy.executors"], "SingleThreadedExecutor", lambda: executor)
    if failed:
        executor.add_node.side_effect = RuntimeError("add failed")
        with pytest.raises(RuntimeError, match="add failed"):
            RosEndpoints(node)
    else:
        endpoints = RosEndpoints(node)
        endpoints.close()
        endpoints.close()
    executor.add_node.assert_called_once_with(node)
    executor.shutdown.assert_called_once_with()
    assert node.context.ok() and not node.destroyed
