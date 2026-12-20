"""ROS 1 native receive clocks and queued feedback on a private loopback Master."""

import importlib.util
import logging
import subprocess
import sys

import pytest

from omo import _clock as time
from tests.omo.test_ros1_loopback import _device, _environment
from tests.omo.test_ros_cpp_loop import _wait


def test_native_ros1_receive(tmp_path):
    if importlib.util.find_spec("omo._ros1_native") is None:
        pytest.skip("native ROS 1 extension is not built")
    subprocess.run([sys.executable, "-m", "tests.omo.test_ros1_receive"],
                   env=_environment(tmp_path), check=True, timeout=30)


def _exercise(node, rospy):
    from sensor_msgs.msg import Imu, JointState

    api, handle = node.api, node.handle
    publishers = []
    for index in range(23):
        message = Imu if index == 22 else JointState
        topic = f"/bench/burst_{index}"
        publishers.append(rospy.Publisher(topic, message, queue_size=10))
        # Keep a deeper FIFO on one topic to detect coalescing of callbacks
        # within a batch. All other subscriptions retain only their newest value.
        depth = 3 if index == 0 else 1
        kind = f"sensor_msgs/msg/{message.__name__}"
        assert node.create_subscription(kind, topic, None, {"depth": depth}) == index
        assert api.transport_receipt(handle, index) is None
    _wait(lambda: all(pub.get_num_connections() for pub in publishers), "ROS 1 inputs")
    peer = node._peer_proxy(node.full_name)

    def queued(count):
        # Wait for TCPROS reception without spinning the OMO callback queue.
        # getBusStats counts arrivals even when a depth-one queue replaces a packet.
        # Noetic's roscpp returns the stats array directly. Some versions
        # wrap it in the usual XML-RPC status, message, value response.
        reply = peer.getBusStats(node.full_name)
        inputs = (reply[2] if reply[0] == 1 else reply)[1]
        received = {name: sum(link[2] for link in links) for name, links in inputs}
        return all(received.get(pub.resolved_name) == count for pub in publishers)

    def burst(end):
        for number in range(end - 2, end + 1):
            for index, pub in enumerate(publishers):
                message = pub.data_class()
                message.header.stamp = rospy.Time(number, index)
                pub.publish(message)
        _wait(lambda: queued(end), "queued ROS 1 burst")
        # Separate the two clock boundaries without assuming a transport latency.
        time.sleep(.05)
        return time.monotonic(), node.now_ns()

    def check(index, number, generation, start):
        received, wall, payload, sequence = node.latest(index)
        transport_sequence, receipt_ns = api.transport_receipt(handle, index)
        assert transport_sequence == sequence == generation
        assert start[0] <= received <= time.monotonic()
        assert 0 < receipt_ns < start[1] <= wall <= node.now_ns()
        assert payload["header"]["stamp"] == {"sec": number, "nanosec": index}

    start = burst(3)
    seen = [0] * len(publishers)
    # Foreground polls rotate through ready inputs before revisiting the FIFO.
    for index in [*range(len(publishers)), 0, 0]:
        assert api.poll(handle, 0) == index
        seen[index] += 1
        check(index, seen[index] if index == 0 else 3, seen[index], start)
    assert seen == [3] + [1] * 22
    assert api.poll(handle, 0) is None

    # Once the monitor has an initial snapshot, a background poll drains the
    # ready set in C++ without returning a Python callback per message.
    api.feedback_start(handle, dict(joint_index=0, imu_index=22, io=dict(clocks=None, freshness=None)))
    try:
        start = burst(6)
        assert api.poll(handle, 100_000_000) is None
        for index, count in enumerate(seen):
            check(index, 6, 2 * count, start)
        assert api.poll(handle, 0) is None
    finally:
        api.feedback_stop(handle)


if __name__ == "__main__":
    logging.getLogger("rosout")
    from omo.ros.ros1_native import open_ros1_node

    with _device() as driver:
        driver.paused = True
        reader = open_ros1_node("omo_receive")
        try:
            _exercise(reader, driver.rospy)
        finally:
            reader.destroy_node()
            reader.api.shutdown()
