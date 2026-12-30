"""Local ROS 2 integration using fresh, synthetic topics and standard messages only."""

import importlib.util
import os
import secrets
import subprocess
import sys
import tempfile
import time
from functools import partial
from pathlib import Path


def test_native_ros_loop():
    import pytest

    spec = importlib.util.find_spec("omo._ros_native")
    if spec is None:
        pytest.skip("native ROS 2 extension is not built")
    # Keep ROS initialization, environment overrides and any failed teardown in
    # the child. A broken build or a missing linked library must fail this test.
    subprocess.run(
        [sys.executable, "-I", "-B", str(Path(__file__).resolve()), str(Path(spec.origin).parents[1])],
        check=True, timeout=35,
    )


def _wait(predicate, description):
    deadline = time.monotonic() + 6
    while not (result := predicate()):
        if time.monotonic() >= deadline:
            raise AssertionError(f"ROS discovery timed out for {description}")
        time.sleep(.02)
    return result


def _reject(error, operation, *args):
    try:
        operation(*args)
    except error:
        return
    raise AssertionError(f"{operation.__name__} accepted invalid input")


def test_dynamic_message_support():
    """Exercise both SDK loaders without opening a node or publishing."""
    if importlib.util.find_spec("omo._ros_native") is None:
        import pytest

        pytest.skip("native ROS 2 extension is not built")
    from omo import _ros_native as api

    for kind in ("omo_missing_pkg/msg/Unknown", "std_msgs/msg/OmoMissing", "invalid"):
        _reject(RuntimeError, api.check_message, kind)
        # Release the libraries after each message, including conversion failures.
        _reject(ValueError, api.check_message, "std_msgs/msg/Bool", {"data": 1})
        assert api.check_message("std_msgs/msg/String", {"data": "ok"}) == {"data": "ok"}
        assert api.check_message("sensor_msgs/msg/JointState", {"name": ["a"]})["name"] == ["a"]


def _exercise():
    from omo import _clock as time
    from omo import _ros_native as api

    prefix = "synthetic_" + secrets.token_hex(8)
    sender, receiver = prefix + "_sender", prefix + "_receiver"
    tx = api.open_node(sender, "/", True)
    rx = api.open_node(receiver, "/", True)
    joints = {
        "header": {"stamp": {"sec": 12, "nanosec": 34}, "frame_id": "sample"},
        "name": ["B", "A"], "position": [0.5, -0.25], "velocity": [1.0, 2.0], "effort": [],
    }
    matrix = {
        "layout": {"data_offset": 0, "dim": [
            {"label": "row", "size": 2, "stride": 4},
            {"label": "column", "size": 2, "stride": 2},
        ]},
        "data": [0.5, -2.25, 3.0, 4.0],
    }
    for suffix, message_type, values in (
        ("joints", "sensor_msgs/msg/JointState", joints),
        ("matrix", "std_msgs/msg/Float64MultiArray", matrix),
    ):
        topic = f"/{prefix}/{suffix}"
        assert api.check_message(message_type, values) == values
        _reject(ValueError, api.check_message, message_type, {"bad_field": 1})
        reader = api.endpoint(rx, False, message_type, topic, 1, True, False)
        writer = api.endpoint(tx, True, message_type, topic, 1, True, False)
        assert _wait(partial(api.count, tx, writer), topic) == 1
        _wait(lambda: (sender, "/") in api.nodes(rx), sender)
        for observer, publishers, peer in ((rx, True, sender), (tx, False, receiver)):
            # Endpoint discovery can precede the node name in Humble.
            def resolved(observer=observer, publishers=publishers, topic=topic):
                peers = api.graph(observer, topic, publishers)
                if peers and all(p[0] not in ("", "_NODE_NAME_UNKNOWN_") for p in peers):
                    return peers
                return None

            [endpoint] = _wait(resolved, topic)
            assert endpoint[:3] == (peer, "/", message_type)
            assert len(endpoint) == 7 and all(type(n) is int for n in endpoint[3:6])
            assert isinstance(endpoint[6], bytes) and len(endpoint[6]) in (16, 24) and any(endpoint[6][:16])
            if publishers and suffix == "joints":
                api.bind_dds_reader(rx, reader, endpoint[6].hex())
                _reject(RuntimeError, api.bind_dds_reader, rx, reader, endpoint[6].hex())
        assert api.latest(rx, reader) is None
        assert api.poll(rx, 0) is None

        # Both a failed conversion and a newer preparation invalidate old tokens.
        token = api.prepare(tx, writer, values)
        _reject(ValueError, api.prepare, tx, writer, {"bad_field": 1})
        _reject(RuntimeError, api.publish, tx, writer, token)
        token = api.prepare(tx, writer, values)
        _reject(TypeError, api.prepare, tx, writer, None)
        _reject(RuntimeError, api.publish, tx, writer, token)
        stale = api.prepare(tx, writer, {})
        token = api.prepare(tx, writer, values)
        _reject(RuntimeError, api.publish, tx, writer, stale)
        before = time.monotonic()
        api.publish(tx, writer, token)
        _reject(RuntimeError, api.publish, tx, writer, token)
        assert api.poll(rx, 3_000_000_000) == reader
        first = api.latest(rx, reader)
        received, stamp, payload, seq = first
        assert before <= received <= time.monotonic()
        assert type(stamp) is int and stamp > 0
        assert seq == 1 and payload == values
        assert api.poll(rx, 0) is None
        assert api.latest(rx, reader) == first

        # A shorter second frame must clear omitted fields, preserve old snapshots
        # and increment only this subscription's sequence.
        api.publish(tx, writer, api.prepare(tx, writer, {}))
        assert api.poll(rx, 3_000_000_000) == reader
        second = api.latest(rx, reader)
        assert second[0] >= received and second[3] == 2
        assert second[2]["name" if suffix == "joints" else "data"] == []
        assert first[2] == values
        if suffix == "joints":
            other = api.open_node(prefix + "_other", "/", True)
            rejected = api.endpoint(other, False, message_type, topic, 1, True, False)
            _wait(lambda writer=writer: api.count(tx, writer) == 2, topic)
            [publisher] = _wait(partial(api.graph, other, topic, True), topic)
            wrong = bytearray(publisher[6])
            wrong[0] ^= 1
            api.bind_dds_reader(other, rejected, wrong.hex())
            api.publish(tx, writer, api.prepare(tx, writer, values))
            _reject(RuntimeError, api.poll, other, 3_000_000_000)
            assert api.poll(rx, 3_000_000_000) == reader
            assert api.latest(other, rejected) is None
        assert api.remove_writer(tx, writer) is True
        _reject(RuntimeError, api.count, tx, writer)


if __name__ == "__main__":
    # This entry point also runs on ROS boards without pytest installed.
    if not __debug__:
        raise RuntimeError("ROS integration tests require Python assertions")
    if len(sys.argv) == 2:
        sys.path.insert(0, sys.argv[1])
    for key in (
        "ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "ROS_AUTOMATIC_DISCOVERY_RANGE",
        "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE", "CYCLONEDDS_URI",
    ):
        os.environ.pop(key, None)
    domains = [str(i) for i in range(1, 101) if str(i) != os.environ.get("ROS_DOMAIN_ID")]
    with tempfile.TemporaryDirectory() as workspace:
        os.environ.update(ROS_DOMAIN_ID=secrets.choice(domains), ROS_LOCALHOST_ONLY="1",
                          ROS_HOME=workspace, ROS_LOG_DIR=workspace, SKIP_DEFAULT_XML="1")
        _exercise()
