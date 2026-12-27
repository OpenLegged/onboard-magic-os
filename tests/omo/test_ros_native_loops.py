"""Native ROS 1 and ROS 2 integration loops against synthetic localhost peers.

The test bodies launch this module as a subprocess with one of the explicit
mode names below so each integration runs with its own clean environment.
"""

import os
import sys
from pathlib import Path

if __name__ == "__main__":
    _root = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(_root / "src"), str(_root)]


import importlib.util
import json
import logging
import secrets
import subprocess
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from copy import deepcopy
from enum import IntEnum
from functools import partial
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest
from botlab.compat import zip

from omo import _clock as time
from tests.omo.test_ros_cpp_loop import _wait

# -- ROS 2 mapped loop ------------------------------------------------


def test_native_mapped_loop():
    _local_loop("sample")


def test_native_mapped_calibration():
    _local_loop("calibration")


def test_native_mapped_periodic_sender():
    _local_loop("stream")


def test_native_mapped_single_topic():
    _local_loop("single")


def test_native_mapped_position_periodic_sender():
    _local_loop("position")


def test_native_mapped_split_fields_periodic_sender():
    _local_loop("fields")


def test_native_mapped_shared_feedback_and_numeric_motor_ids():
    _local_loop("selectors")


def test_native_prepared_packets_keep_constants_and_refresh_stamps():
    _local_loop("constants")


def _local_loop(case):
    import pytest

    spec = importlib.util.find_spec("omo._ros_native")
    if spec is None:
        pytest.skip("native ROS 2 extension is not built")
    subprocess.run([sys.executable, "-I", "-B", str(Path(__file__).resolve()), "ros2-mapped",
                    str(Path(spec.origin).parent), case],
                   check=True, timeout=35)


def _native_only_sdk():
    # C++ SDKs can ship the RMW libraries without Python bindings. This test
    # needs the public QoS enum values but no Python node, codec or service.
    if importlib.util.find_spec("rclpy") is not None:
        return
    sys.modules["rclpy"] = SimpleNamespace(init=lambda **kw: None, ok=lambda: False)
    sys.modules["rclpy.signals"] = SimpleNamespace(SignalHandlerOptions=SimpleNamespace(NO=0))
    sys.modules["rclpy.qos"] = SimpleNamespace(
        QoSProfile=SimpleNamespace,
        ReliabilityPolicy=IntEnum("ReliabilityPolicy", "RELIABLE BEST_EFFORT"),
        DurabilityPolicy=IntEnum("DurabilityPolicy", "TRANSIENT_LOCAL VOLATILE"),
    )
    sys.modules["rosidl_runtime_py.convert"] = SimpleNamespace(message_to_ordereddict=None)
    sys.modules["rosidl_runtime_py.utilities"] = SimpleNamespace(get_message=None)


def _mapped_profile(prefix, *, receipt, imu, calibration=False):
    from omo.adapter.manifest import _validate_profile
    from tests.omo.support import _profile as device_profile

    doc = device_profile().document
    if calibration:
        doc["behaviors"]["hold"].update(kp={"joint0": 10, "joint1": 20}, kd={"joint0": .5, "joint1": .8})
    else:
        doc["lifecycle"]["on_stop"].insert(0, dict(action="damping", kd=.5, duration_s=.035))
    doc["protection"]["stop_receipt"] = None
    io = doc["io"]
    io.pop("services")
    inputs, outputs = {}, {}
    joint, command = io.pop("joint_state"), io.pop("joint_command")
    driver = f"/{prefix}"
    for i, name in enumerate(("A", "B")):
        key = f"joint{i}"
        inputs[name] = dict(joint, node=driver, topic=f"{driver}/{name}", joints=[key],
                            fields=dict(stamp="header.stamp", name="name", position="position",
                                        velocity="velocity", effort="effort"))
        # Standard scalar fields let the test exercise nested command paths
        # and separate publishers without a custom message package.
        outputs[name] = dict(command, node=driver, topic=f"{driver}/{name}_out", joint=key,
                             type="geometry_msgs/msg/TwistStamped",
                             fields=dict(stamp="header.stamp", position="twist.linear.x",
                                         velocity="twist.linear.y", effort="twist.linear.z",
                                         kp="twist.angular.x", kd="twist.angular.y"))
    inputs["pressure"] = dict(node=driver, topic=f"{driver}/pressure", type="sensor_msgs/msg/FluidPressure",
                              fields={"stamp": "header.stamp"}, sensor="pressure", size=1, field="fluid_pressure")
    io.update(inputs=inputs, outputs=outputs)
    if imu:
        io["imu"].update(node=driver, topic=f"{driver}/imu")
    else:
        io["imu"] = None
    if receipt:
        io["clocks"] = None
    return _validate_profile(doc)


def _feed(api, driver, writers, done):
    while not done.wait(.01):
        sec, ns = divmod(time.time_ns(), 10**9)
        for name, writer in writers.items():
            body = dict(header=dict(stamp=dict(sec=sec, nanosec=ns)))
            if name in ("A", "B"):
                body.update(name=[name], position=[.2 if name == "A" else -.4], velocity=[.1], effort=[.1])
            elif name == "pressure":
                body.update(fluid_pressure=.125)
            elif name == "lowstate":
                # Reuse the three fixed-size arrays as sparse motor columns
                # so the driver needs only standard ROS messages.
                position = [0.] * 9
                position[7], position[2] = .2, -.4
                body.update(orientation={"w": 1.}, angular_velocity={"x": .375},
                            orientation_covariance=position, angular_velocity_covariance=[.1] * 9,
                            linear_acceleration_covariance=[.25] * 9)
            else:
                body.update(orientation={"w": 1.})
            api.publish(driver, writer, api.prepare(driver, writer, body))


def _mapped_exercise(api, driver, readers, profile):
    from omo.real.graph import describe
    from omo.real.reader import read_ros
    from omo.real.ros_port import RosPort
    from omo.real.samples import map_recording
    from tests.omo.conftest import control
    from tests.omo.support import _arm
    from tests.omo.test_ros_cpp_loop import _wait

    report = describe(profile)
    read_ros(report, timeout=2., samples=3)
    assert not report["differences"], report
    assert report["quality"]["pairs"] == 3
    if profile.document["io"]["clocks"] is not None:
        report.update(action="inspect", device_id="demo")
        assert len(map_recording(profile, "demo", report)) == 3
    with RosPort(profile, "demo") as port:
        assert port._stream is not None and port._publisher is None
        state = port.read().state
        assert state.measurements == {"pressure": (.125,)}
        assert [joint.position for joint in state.joints] == [.1, .4]
        _wait(lambda: port.read().state.sequence > state.sequence, "native read-only feedback")
        if profile.document["io"]["imu"]:
            _wait(lambda: port.read().state.imu is not None, "optional monitor IMU")
    assert port._stream is None and not port.publish_attempted
    with RosPort(profile, "demo", output=True) as port:
        assert port._transport.native
        for spec in profile.document["io"]["outputs"].values():
            def resolved(spec=spec):
                return any(p.node_name == spec["node"][1:]
                           for p in port._node.get_subscriptions_info_by_topic(spec["topic"]))

            _wait(resolved, spec["topic"])
        sender = _arm(port)
        health, recording, stamp = port.sample()
        frame = control(target_id="demo", expires_at=sender.guard.clock() + .2)
        sender.tick(health, recording=recording, stamp=stamp, frame=frame)
        remaining = set(readers)
        while remaining:
            index = api.poll(driver, 2_000_000_000)
            assert index in remaining, remaining
            remaining.remove(index)
            payload = api.latest(driver, index)[2]
            assert payload["header"]["stamp"] == stamp
            assert payload["twist"]["angular"]["x"] == readers[index]
        port.damping_health()
        port.detach_writer()


def _calibrate(prefix):
    from omo.real.ros_port import RosPort
    from tests.omo.test_live_calibration_stream import exercise_calibration
    from tests.omo.test_ros_cpp_loop import _wait

    profile = _mapped_profile(prefix, receipt=True, imu=True, calibration=True).for_live("demo", calibration=True)
    with RosPort(profile, "demo", output=True) as port:
        assert port._transport.native and len(port._subscriptions) == 2
        for spec in profile.document["io"]["outputs"].values():
            _wait(lambda spec=spec: port._node.get_subscriptions_info_by_topic(spec["topic"]), spec["topic"])
        exercise_calibration(port, [.1, .4])


def _stream_profile(prefix, names, case):
    from omo.adapter.manifest import _validate_profile
    from tests.omo.support import _profile as device_profile

    doc = device_profile().document
    if case in ("fields", "position"):
        del doc["limits"]["gains"]
    else:
        doc["lifecycle"]["on_stop"].insert(0, dict(action="damping", kd=.5, duration_s=.035))
    doc["protection"]["stop_receipt"] = None
    doc["protection"]["sender_watchdog"]["target_timeout_s"] = 5.
    doc["joints"].update(canonical_order=names, groups={"all": names}, vendor_map={n: n for n in names})
    doc["calibration"]["joints"] = {n: dict(direction=1, zero_rad=0) for n in names}
    for key, limits in doc["limits"].items():
        if key == "gains":
            for column in ("kp", "kd"):
                limits[column] = dict.fromkeys(names, limits[column]["joint0"])
        else:
            doc["limits"][key] = dict.fromkeys(names, limits["joint0"])
    io = doc["io"]
    io.pop("services")
    joint, command = io.pop("joint_state"), io.pop("joint_command")
    io.update(imu=None, clocks={"joint_state": "ros"}, inputs={}, outputs={})
    io["rates"]["command_hz"] = 500
    driver = "/" + prefix
    # Deliberately use a different binding order and model order.
    for name in reversed(names):
        io["inputs"][name] = dict(
            node=driver, topic=f"{driver}/{name}", type="geometry_msgs/msg/Vector3Stamped",
            joint=name, units=joint["units"],
            fields=dict(stamp="header.stamp", position="vector.x", velocity="vector.y", effort="vector.z"),
        )
        if case == "fields":
            continue
        if case == "position":
            io["outputs"][name] = dict(
                node=driver, topic=f"{driver}/{name}_out", type="sensor_msgs/msg/JointState",
                joints=[name], units=joint["units"],
                fields=dict(stamp="header.stamp", name="name", position="position",
                            velocity="velocity", effort={"constant": 0}),
            )
            continue
        io["outputs"][name] = dict(
            command, node=driver, topic=f"{driver}/{name}_out", type="geometry_msgs/msg/TwistStamped",
            joint=name, fields=dict(stamp="header.stamp", position="twist.linear.x",
                                    velocity="twist.linear.y", effort="twist.linear.z",
                                    kp="twist.angular.x", kd="twist.angular.y"),
        )
    if case == "fields":
        # The same joints on both topics, with a different column per topic.
        for field in ("position", "velocity"):
            io["outputs"][field] = dict(
                node=driver, topic=f"{driver}/{field}_out", type="sensor_msgs/msg/JointState",
                joints=names[::-1], fields={field: field},
            )
    # Both measurements share the first joint's physical input.
    io["inputs"]["pressure"] = dict(
        node=driver, topic=f"{driver}/{names[0]}", type="geometry_msgs/msg/Vector3Stamped",
        fields={"stamp": "header.stamp"}, sensor="pressure", field="vector.z", size=1,
    )
    io["inputs"]["reordered"] = dict(
        io["inputs"]["pressure"], sensor="probe", field=["vector.z", "vector.x", "vector.y"], size=3,
    )
    io["inputs"]["left"] = dict(io["inputs"]["pressure"], sensor="pair", field="vector.x", size=2, indices=[1])
    io["inputs"]["right"] = dict(io["inputs"]["left"], topic=f"{driver}/{names[-1]}", indices=[0])
    return _validate_profile(doc)


def _mapped_periodic(api, driver, prefix, count, case):
    from omo.real.ros_port import RosPort
    from tests.omo.conftest import control, pd
    from tests.omo.support import _arm
    from tests.omo.test_ros_cpp_loop import _wait

    names = [f"q{i+1}" for i in range(count)]
    profile = _stream_profile(prefix, names, case)
    io = profile.document["io"]
    writers, readers = [], {}
    for name in names:
        source = io["inputs"][name]
        writers.append(api.endpoint(driver, True, source["type"], source["topic"], 1, False, False))
    for alias, sink in io["outputs"].items():
        reader = api.endpoint(driver, False, sink["type"], sink["topic"], 1, True, False)
        readers[reader] = alias if case == "fields" else names.index(alias)
    done, advance, resume, skewed, freeze = (threading.Event() for _ in range(5))

    def feed():
        partial_batches = 0
        while not done.wait(.005):
            # All sources keep arriving through skew. Only freeze stops one.
            moved = advance.is_set()
            hold = moved and not resume.is_set()
            now = time.time_ns()
            for i, writer in enumerate(writers):
                last = i == len(writers) - 1
                if freeze.is_set() and last:
                    continue
                advanced = moved and not (hold and last)
                sec, ns = divmod(now - (0 if advanced else 90_000_000), 10**9)
                message = dict(header=dict(stamp=dict(sec=sec, nanosec=ns)),
                               vector=dict(x=i/100 + (.5 if advanced else 0.), y=.1, z=.75 if advanced else .25))
                api.publish(driver, writer, api.prepare(driver, writer, message))
            if hold:
                partial_batches += 1
                if partial_batches >= 3:
                    skewed.set()

    def repeated(offset):
        first, repeated = {}, set()

        def columns(delta):
            positions = [i/100 + delta for i in reversed(range(count))]
            return {"position": positions, "velocity": [.5 - q for q in positions]}

        original, expected = columns(0.), columns(offset)

        def poll():
            index = api.poll(driver, 100_000_000)
            if index is None:
                return False
            _, _, msg, sequence = api.latest(driver, index)
            stamp = msg["header"]["stamp"]
            if case == "fields":
                field = readers[index]
                assert stamp == {"sec": 0, "nanosec": 0}
                assert not msg["name"] and not msg["effort"]
                assert not msg["velocity" if field == "position" else "position"]
                if offset and index not in first and msg[field] == original[field]:
                    # The previous decision can already be queued on a reader.
                    return False
                assert msg[field] == expected[field]
                current = sequence  # This output has no stamp mapping.
            else:
                if case == "position":
                    assert msg["name"] == [names[readers[index]]]
                    assert msg["velocity"] == [.5] and msg["effort"] == [0.]
                    position, = msg["position"]
                else:
                    position = msg["twist"]["linear"]["x"]
                if position != readers[index]/100 + offset:
                    return False
                current = stamp["sec"] * 10**9 + stamp["nanosec"]
            if current > first.setdefault(index, current):
                repeated.add(index)
            return len(repeated) == len(readers)

        _wait(poll, "repeated native publications on every mapped output")

    with ThreadPoolExecutor(max_workers=1) as executor:
        worker = executor.submit(feed)
        try:
            with RosPort(profile, "demo", output=True) as port:
                assert port._transport.native and len(port._subscriptions) == len(names)
                for ep in io["outputs"].values():
                    _wait(lambda ep=ep: port._node.get_subscriptions_info_by_topic(ep["topic"]), ep["topic"])
                sender = _arm(port)
                guard = sender.guard
                guard.health_s = .15
                lease = SimpleNamespace(deadline=guard.clock() + 10.)
                stream = sender.delegate(port, "position_pd", lease, None)
                assert stream is not None

                def offer(sequence, offset):
                    health, raw, _ = port.sample()
                    guard.tick(health)
                    targets = []
                    for i, name in enumerate(names):
                        q = i/100 + offset
                        extra = dict(dq_des=.5, tau_ff=.75) if case == "position" else {}
                        if case == "fields":
                            extra = dict(dq_des=.5 - q, tau_ff=.75)
                        targets.append((name, pd(q_des=q, **extra)))
                    frame = control(sequence=sequence, targets=targets, target_id="demo",
                                    expires_at=guard.clock() + .2)
                    guard.submit(frame)
                    assert port.send(frame) and guard.pending is frame
                    stream.collect(wait=True)
                    assert guard.pending is None
                    return raw

                try:
                    initial = offer(1, 0.)
                    last = (count - 1) / 100
                    assert initial.measurements == {"pressure": (.25,), "probe": (.25, 0., .1), "pair": (last, 0.)}
                    assert api.stream_feedback(port._node.handle) > 0
                    repeated(0.)
                    # A failed last conversion must leave the previously
                    # submitted target intact and release every writer slot.
                    invalid = dict.fromkeys(names, pd(q_des=.01))
                    invalid[names[0]] = object()  # output order is reversed
                    try:
                        api.prepare_outputs(stream.handle, stream.plan, invalid)
                    except RuntimeError as exc:
                        assert "mapped command target" in str(exc)
                    else:
                        raise AssertionError("invalid mapped target accepted")
                    repeated(0.)
                    if count > 1:
                        advance.set()
                        assert skewed.wait(2.)
                        # Every physical channel advanced for longer than health_s.
                        # Different sensor clocks must not freeze faster inputs.
                        time.sleep(guard.health_s + .04)
                        _, cached, _ = port.sample()
                        assert cached["joint_state"]["position"] == [i/100 + .5 for i in range(count-1)] + [last]
                        assert cached.measurements["pressure"] == (.75,)
                        assert cached.measurements["pair"] == (last, .5)
                        assert port.input_times.skew_ms > 50
                    resume.set()
                    advance.set()

                    def aligned():
                        _, sample, _ = port.sample()
                        return sample if sample.measurements["pair"] == (last + .5, .5) else None

                    updated = _wait(aligned, "re-aligned feedback")
                    assert updated.measurements["probe"] == (.75, .5, .1)
                    assert updated.measurements["pair"] == (last + .5, .5)
                    assert updated["joint_state"]["position"] == [i/100 + .5 for i in range(len(names))]
                    offer(2, .0001)
                    repeated(.0001)
                    # The driver stops publishing the final channel. No
                    # Python calls to the sender between freeze and silence.
                    freeze.set()
                    _wait(lambda: api.poll(driver, 100_000_000) is None, "native feedback expiry")
                    assert api.poll(driver, 100_000_000) is None
                finally:
                    error = stream.close()
                assert f"sender health stale on /{prefix}/{names[-1]} " in error, error
                assert "elapsed " in error and "limit " in error, error
                assert port.last_stream_sequence > 2
        finally:
            done.set()
            worker.result()


def _selectors(api, driver, prefix, *, constants=False):
    from omo.adapter import MANIFEST_PATH, validate_manifest
    from omo.adapter.manifest import read_yaml
    from omo.real.ros_port import RosPort
    from tests.omo.conftest import EXAMPLE, control, pd
    from tests.omo.support import _arm
    from tests.omo.test_ros_cpp_loop import _wait

    path = EXAMPLE / MANIFEST_PATH
    doc = read_yaml(path)
    source = dict(
        node=f"/{prefix}", topic=f"/{prefix}/state", type="sensor_msgs/msg/Imu",
        fields=dict(
            stamp="header.stamp",
            joints=dict(position="orientation_covariance", velocity="angular_velocity_covariance",
                        effort="linear_acceleration_covariance"),
            imu=dict(orientation="orientation", angular_velocity="angular_velocity",
                     linear_acceleration="linear_acceleration"),
        ),
    )
    sink = dict(node=f"/{prefix}", topic=f"/{prefix}/command", type="sensor_msgs/msg/Joy",
                fields=dict(stamp="header.stamp", joints=dict(position="axes", id="buttons")))
    if constants:
        sink["fields"]["header.frame_id"] = {"constant": "bench"}
    doc["io"] = dict(command_hz=200, inputs={"lowstate": source}, outputs={"motors": sink},
                     clocks={"lowstate": "ros"}, vendor_map={
                         "joint0": dict(input="lowstate.joints[7]", output="motors.joints[id=641]"),
                         "joint1": dict(input="lowstate.joints[2]", output="motors.joints[id=15]"),
                     })
    profile = validate_manifest(doc, path=path)
    writer = api.endpoint(driver, True, source["type"], source["topic"], 1, False, False)
    reader = api.endpoint(driver, False, sink["type"], sink["topic"], 1, True, False)
    done = threading.Event()
    with ThreadPoolExecutor(max_workers=1) as executor:
        worker = executor.submit(_feed, api, driver, {"lowstate": writer}, done)
        try:
            with RosPort(profile, "demo", output=True) as port:
                assert port._transport.native and len(port._subscriptions) == 1
                _wait(lambda: port._node.get_subscriptions_info_by_topic(sink["topic"]), sink["topic"])
                sender = _arm(port)
                guard = sender.guard
                stream = sender.delegate(port, "position_pd", SimpleNamespace(deadline=guard.clock() + 10.), None)
                assert stream is not None
                try:
                    state = port.read().state
                    assert [j.position for j in state.joints] == [.1, .4]
                    assert [j.velocity for j in state.joints] == [.1, -.1]
                    assert [j.effort for j in state.joints] == [.25, -.25]
                    assert state.imu.orientation == (1., 0., 0., 0.)
                    assert state.imu.angular_velocity == (.375, 0., 0.)
                    guard.tick(port.sample()[0])
                    frame = control(target_id="demo", expires_at=guard.clock() + .2,
                                    targets=(("joint1", pd(.5)), ("joint0", pd(.15))))
                    guard.submit(frame)
                    assert port.send(frame)
                    stream.collect(wait=True)
                    stamps = []
                    for _ in range(2):
                        assert api.poll(driver, 2_000_000_000) == reader
                        message = api.latest(driver, reader)[2]
                        assert message["buttons"] == [641, 15]
                        assert all(type(motor_id) is int for motor_id in message["buttons"])
                        assert message["axes"] == [.25, -.5]
                        if constants:
                            assert message["header"]["frame_id"] == "bench"
                        stamps.append(message["header"]["stamp"])
                    assert stamps[0] != stamps[1]
                finally:
                    error = stream.close()
                assert not error, error
        finally:
            done.set()
            worker.result()


def _mapped_run(extension_dir, case):
    import omo

    omo.__path__.append(extension_dir)
    from omo import _ros_native as api
    from omo.real import reader, ros_port
    from omo.ros.native import open_node

    _native_only_sdk()
    reader.open_node = ros_port.open_node = partial(open_node, local=True)
    prefix = "mapped_" + secrets.token_hex(8)
    driver = api.open_node(prefix, "/", True)
    if case in ("selectors", "constants"):
        _selectors(api, driver, prefix, constants=case == "constants")
        return
    counts = {"stream": 22, "single": 1, "position": 2, "fields": 2}
    if case in counts:
        _mapped_periodic(api, driver, prefix, counts[case], case)
        return
    sources = dict(A="JointState", B="JointState", pressure="FluidPressure", imu="Imu")
    writers = {name: api.endpoint(driver, True, f"sensor_msgs/msg/{kind}", f"/{prefix}/{name}", 1, False, False)
               for name, kind in sources.items()}
    readers = {api.endpoint(driver, False, "geometry_msgs/msg/TwistStamped", f"/{prefix}/{name}_out",
                            1, True, False): gain for name, gain in (("A", 10.), ("B", 20.))}
    done = threading.Event()
    with ThreadPoolExecutor(max_workers=1) as executor:
        worker = executor.submit(_feed, api, driver, writers, done)
        try:
            if case == "calibration":
                _calibrate(prefix)
                return
            for receipt, imu in ((False, False), (True, True)):
                _mapped_exercise(api, driver, readers, _mapped_profile(prefix, receipt=receipt, imu=imu))
        finally:
            done.set()
            worker.result()

# -- ROS 2 stream loop ------------------------------------------------


def test_native_periodic_loop():
    import pytest

    spec = importlib.util.find_spec("omo._ros_native")
    if spec is None:
        pytest.skip("native ROS 2 extension is not built")
    subprocess.run(
        [sys.executable, "-I", "-B", str(Path(__file__).resolve()), "ros2-stream",
         str(Path(spec.origin).parents[1])],
        check=True, timeout=35,
    )


def _stream_wait(probe, description):
    until = time.monotonic() + 5
    while not (result := probe()):
        if time.monotonic() >= until:
            raise AssertionError(f"timeout waiting for {description}")
        time.sleep(.01)
    return result


def _stream_exercise():
    from omo import _clock as time
    from omo import _ros_native as api

    prefix = "synthetic_stream_" + secrets.token_hex(8)
    host_name, peer_name = prefix + "_host", prefix + "_peer"
    host = api.open_node(host_name, "/", True)
    peer = api.open_node(peer_name, "/", True)
    joint_type = "sensor_msgs/msg/JointState"
    names = [f"j{i}" for i in range(22)]
    hz = 500.

    def joint_message(value):
        return dict(header=dict(stamp=dict(sec=7, nanosec=0), frame_id="bench"),
                    name=names.copy(), position=[value] * len(names),
                    velocity=[0.] * len(names), effort=[0.] * len(names))

    def endpoints(suffix, kind, fields, *, output):
        topic = f"/{prefix}/{suffix}"
        publisher, receiver = (host, peer) if output else (peer, host)
        # Latest-only, best effort for the command, reliable for synthetic feedback.
        reader = api.endpoint(receiver, False, kind, topic, 1, not output, False)
        writer = api.endpoint(publisher, True, kind, topic, 1, not output, False)
        _stream_wait(lambda: api.count(publisher, writer) == 1, topic)
        for pubs, node in ((True, host_name if output else peer_name), (False, peer_name)):
            if not pubs and not output:
                continue
            _stream_wait(lambda pubs=pubs, node=node: [p[:3] for p in api.graph(host, topic, pubs)]
                  == [(node, "/", kind)], f"{topic} graph")
        return writer, reader, dict(topic=topic, node="/" + peer_name, type=kind, fields=fields)

    columns = {key: key for key in ("name", "position", "velocity", "effort")}
    state_tx, state_rx, state = endpoints(
        "observed", joint_type, dict(columns, stamp="header.stamp", publish_stamp="header.stamp",
                                     meas_stamp="header.stamp"), output=False)
    tx, rx, command = endpoints(
        "requested", joint_type, dict(columns, stamp="header.stamp", frame_id="header.frame_id"), output=True)
    io = dict(clocks=None, joint_state=state, joint_command=command)
    config = dict(joint_index=state_rx, imu_index=None, order=names, health_s=5., io=io, frame_id="bench")

    def feedback(*, reverse=False):
        msg = joint_message(.125)
        if reverse:
            msg["name"].reverse()
        sec, ns = divmod(time.time_ns(), 10**9)
        msg["header"]["stamp"] = dict(sec=sec, nanosec=ns)
        api.publish(peer, state_tx, api.prepare(peer, state_tx, msg))
        _stream_wait(lambda: api.poll(host, 100_000_000) == state_rx, "synthetic feedback")
        return msg["header"]["stamp"]

    def receive(reader, test=lambda msg: True):
        def poll():
            if api.poll(peer, 100_000_000) == reader:
                payload = api.latest(peer, reader)[2]
                if test(payload):
                    return payload
        return _stream_wait(poll, "a matching periodic publication")

    def idle():
        # Allow an in-flight DDS sample to arrive after the publishing thread joins.
        _stream_wait(lambda: api.poll(peer, 50_000_000) is None, "publisher drain")
        assert api.poll(peer, 100_000_000) is None

    def submit(writer, token):
        assert api.stream_submit(host, writer, token, io["joint_command"]["fields"],
                                 time.monotonic() + 2.) is None
        ack = api.stream_ack(host, True)
        assert ack and api.stream_ack(host, False) is None
        return ack

    # Monitor the same single-array input before any inspection or command
    # session. There is no bound writer, order or command schema.
    api.feedback_start(host, dict(joint_index=state_rx, imu_index=None,
                                  io=dict(clocks=None, freshness=None, joint_state=state)))
    try:
        assert api.stream_sample(host) is None
        feedback(reverse=True)
        observed, imu = api.stream_sample(host)
        assert observed[2]["name"] == names[::-1] and imu is None
        try:
            api.stream_heartbeat(host, time.monotonic() + 1.)
        except RuntimeError as error:
            assert "no live periodic writer" in str(error)
        else:
            raise AssertionError("monitor obtained a writer")
    finally:
        api.feedback_stop(host)
    feedback()
    inspected = api.latest(host, state_rx)
    duplicate = joint_message(9.)
    duplicate["header"]["stamp"] = inspected[2]["header"]["stamp"]
    api.publish(peer, state_tx, api.prepare(peer, state_tx, duplicate))
    _stream_wait(lambda: api.poll(host, 100_000_000) == state_rx, "inspection handoff")
    config["inspection"] = {"joint_state": inspected}
    recorder = api.open_node(prefix + "_recorder", "/", True)
    api.endpoint(recorder, False, joint_type, command["topic"], 1, False, False)
    _stream_wait(lambda: api.count(host, tx) == 2, "recorder discovery")
    api.stream_start(host, tx, config, hz, 0., time.monotonic() + 3.)
    try:
        entry, inertial = api.stream_sample(host)
        assert entry[0] == api.stream_feedback(host) and inertial is None
        assert entry[:3] == inspected[:3]
        del config["inspection"]
        assert api.poll(peer, 10_000_000) is None
        target = joint_message(.25)
        token = api.prepare(host, tx, target)
        (previous, *_), before, first = submit(tx, token)
        assert previous == 0 and before <= first
        api.stream_heartbeat(host, time.monotonic() + 5.)
        del recorder  # Discovery changes must not break the bound driver.
        # Neither editing the Python input nor preparing the next image can
        # alter the active target. Only stream_submit transfers ownership.
        target["position"][0] = 8.
        second = api.prepare(host, tx, joint_message(-.25))
        stamps = []
        while time.monotonic() < first + 1.25:
            msg = receive(rx)
            assert msg["position"] == [.25] * len(names) and msg["name"] == names
            assert msg["header"]["frame_id"] == "bench"
            stamp = msg["header"]["stamp"]
            stamps.append(stamp["sec"] * 10**9 + stamp["nanosec"])
            feedback()
            time.sleep(.04)
        assert len(stamps) > 1 and stamps[-1] > stamps[0] > 7 * 10**9
        (count, longest, gap, late, prepare, publish), before, replaced = submit(tx, second)
        assert count > 1 and first < before <= replaced
        assert 0 <= late + prepare + publish <= gap + 1e-9 and publish <= longest
        receive(rx, lambda msg: msg["position"] == [-.25] * len(names))
        # Two first-write acknowledgements delimit exactly count publication
        # intervals. A depth-one receiver can intentionally skip many samples.
        print(f"ROS stream {count} intervals in {replaced-first:.3f} s, "
              f"{count/(replaced-first):.2f} Hz (target {hz:g}), "
              f"max publish {longest*1000:.3f} ms, max gap {gap*1000:.3f} ms", flush=True)
    finally:
        (last, *_), attempted, error, pending, feedback_pair = api.stream_stop(host)
    assert not error and attempted and last > count and pending is None
    assert feedback_pair == (api.latest(host, state_rx), None)
    idle()

    # Device-side gains. The native binding must only read q, dq and tau_ff,
    # including when a single periodic packet covers all 22 joints.
    from types import SimpleNamespace

    attrs = ("q_des", "dq_des", "kp", "kd", "tau_ff", "tau_min", "tau_max")
    rows = tuple((name, name, -1., .125) for name in names)
    feedback()
    api.stream_start(host, tx, dict(config, writers=[(tx, command)]), hz, 0., time.monotonic() + 5.)
    try:
        part = (False, rows, columns, dict(position=1., velocity=1.), True)
        packet = ("header.frame_id", "bench", (part,))
        plan = api.bind_outputs(host, (packet,), SimpleNamespace, attrs)
        target = SimpleNamespace(q_des=.5, dq_des=.25, tau_ff=-.125)
        tokens = api.prepare_outputs(host, plan, dict.fromkeys(names, target))
        api.stream_submit(host, tx, tokens, None, time.monotonic() + 2.)
        assert api.stream_ack(host, True)
        for _ in range(2):
            msg = receive(rx)
            assert msg["name"] == names and msg["position"] == [-.375] * len(names)
            assert msg["velocity"] == [-.25] * len(names) and msg["effort"] == [.125] * len(names)
    finally:
        _, attempted, error, _, _ = api.stream_stop(host)
    assert attempted and not error
    idle()

    # A position array alone uses exactly the same native periodic path.
    feedback()
    position = dict(command, fields={"position": "position"})
    api.stream_start(host, tx, dict(config, writers=[(tx, position)]), hz, 0., time.monotonic() + 5.)
    try:
        part = (False, rows, position["fields"], {"position": 1.}, True)
        plan = api.bind_outputs(host, ((None, None, (part,)),), SimpleNamespace, attrs)
        tokens = api.prepare_outputs(host, plan, dict.fromkeys(names, SimpleNamespace(q_des=.5)))
        api.stream_submit(host, tx, tokens, None, time.monotonic() + 2.)
        assert api.stream_ack(host, True)
        for _ in range(2):
            msg = receive(rx)
            assert msg["position"] == [-.375] * len(names)
            assert msg["name"] == msg["velocity"] == msg["effort"] == []
            assert msg["header"]["stamp"] == {"sec": 0, "nanosec": 0}
    finally:
        _, attempted, error, _, _ = api.stream_stop(host)
    assert attempted and not error
    idle()

    # Echo measurement time while retaining a cached target. A change of
    # feedback joint order must invalidate that image even without a new target.
    command["fields"] = dict(columns, meas_stamp="header.stamp")
    measured = feedback()
    api.stream_start(host, tx, config, hz, 0., time.monotonic() + 5.)
    try:
        submit(tx, api.prepare(host, tx, joint_message(.5)))
        receive(rx, lambda msg: msg["header"]["stamp"] == measured)
        updated = feedback()
        assert measured != updated
        receive(rx, lambda msg: msg["header"]["stamp"] == updated)
        feedback(reverse=True)

        def fault():
            try:
                api.stream_heartbeat(host, time.monotonic() + 5.)
            except RuntimeError as exc:
                return str(exc)

        assert "joint order" in _stream_wait(fault, "order fault")
    finally:
        _, attempted, error, _, feedback_pair = api.stream_stop(host)
    assert attempted and "joint order" in error
    assert feedback_pair is None
    idle()

    # JointState has no sequence field. Use a standard nested uint32 to
    # observe the actual wire sequence, then let the control lease expire.
    seq_tx, seq_rx, io["joint_command"] = endpoints(
        "sequence", "std_msgs/msg/Float64MultiArray", {"sequence": "layout.data_offset"}, output=True)
    feedback()
    until = time.monotonic() + .6
    api.stream_start(host, seq_tx, config, hz, 0., until)
    try:
        submit(seq_tx, api.prepare(host, seq_tx, {"data": [.25]}))
        a = receive(seq_rx)["layout"]["data_offset"]
        b = receive(seq_rx)["layout"]["data_offset"]
        assert 0 < a < b
        time.sleep(max(0., until - time.monotonic()) + .15)
    finally:
        (last, *_), attempted, error, _, _ = api.stream_stop(host)
    assert attempted and last >= b and "control link lost" in error
    idle()

    # Three writers, three layouts. A JointState shares the Image timestamp
    # and a MultiArray shares the Image's synthetic sequence field.
    img_tx, img_rx, image = endpoints("image", "sensor_msgs/msg/Image",
                                      dict(sequence="height", stamp="header.stamp"), output=True)
    writers = [(tx, dict(command, fields={"stamp": "header.stamp"})),
               (seq_tx, io["joint_command"]), (img_tx, image)]

    def reject(operation, *args):
        try:
            operation(*args)
        except (RuntimeError, ValueError):
            return
        raise AssertionError("accepted an invalid periodic batch")

    def prepare_batch():
        return (api.prepare(host, tx, joint_message(.375)),
                api.prepare(host, seq_tx, {"data": [.625]}),
                api.prepare(host, img_tx, {"width": 8}))

    feedback()
    for wrong in ([], writers[::-1], writers + writers[:1], [(tx, image)]):
        reject(api.stream_start, host, tx, dict(config, writers=wrong), hz, 0., time.monotonic() + 5.)
    # An invalid last header cannot result in a partial write.
    invalid = [*writers[:-1], (img_tx, dict(image, fields={"stamp": "missing"}))]
    api.stream_start(host, tx, dict(config, writers=invalid), hz, 0., time.monotonic() + 5.)
    try:
        reject(api.stream_submit, host, tx, prepare_batch(), None, time.monotonic() + 2.)
        assert api.poll(peer, 50_000_000) is None
    finally:
        assert not api.stream_stop(host)[1]
    api.stream_start(host, tx, dict(config, writers=writers), 5., 0., time.monotonic() + 5.)
    try:
        tokens = prepare_batch()
        deadline = time.monotonic() + 2.
        for bad in (tokens[0], tokens[:-1], (*tokens[:-1], tokens[-1] - 1)):
            reject(api.stream_submit, host, tx, bad, None, deadline)
        reject(api.stream_submit, host, seq_tx, tokens, None, deadline)
        reject(api.stream_submit, host, tx, tokens, {}, deadline)
        api.stream_submit(host, tx, tokens, None, deadline)
        assert api.stream_ack(host, True)[0][0] == 0
        reject(api.stream_submit, host, tx, tokens, None, deadline)
        for seq in (1, 2):
            packets = {}
            while len(packets) < 3:
                index = api.poll(peer, 1_000_000_000)
                assert index is not None and index not in packets
                packets[index] = api.latest(peer, index)[2]
            assert packets[rx]["position"][0] == .375 and packets[seq_rx]["data"] == [.625]
            assert packets[img_rx]["width"] == 8
            assert packets[seq_rx]["layout"]["data_offset"] == packets[img_rx]["height"] == seq
            assert packets[img_rx]["header"]["stamp"] == packets[rx]["header"]["stamp"]
    finally:
        (last, *_), attempted, error, pending, _ = api.stream_stop(host)
    assert attempted and last >= 2 and not error and pending is None
    idle()

    # Simulate a driver publishing an IMU stamp twice before the policy
    # samples it. Neither the payload nor the original receipt may change.
    imu_tx, imu_rx, io["imu"] = endpoints(
        "inertial", "sensor_msgs/msg/Imu",
        dict(stamp="header.stamp", publish_stamp="header.stamp", orientation="orientation",
             angular_velocity="angular_velocity",
             linear_acceleration="linear_acceleration"), output=False)
    config.update(imu_index=imu_rx, background_receive=True)
    feedback()
    api.stream_start(host, seq_tx, config, hz, 0., time.monotonic() + 5.)
    try:
        def send_imu(sec, value):
            msg = dict(header=dict(stamp=dict(sec=sec)), orientation=dict(w=1.), angular_velocity=dict(x=value))
            api.publish(peer, imu_tx, api.prepare(peer, imu_tx, msg))
            api.poll(host, 50_000_000)

        send_imu(1, 1.)
        first = api.latest(host, state_rx)
        duplicate = joint_message(9.)
        duplicate["header"]["stamp"] = first[2]["header"]["stamp"]
        api.publish(peer, state_tx, api.prepare(peer, state_tx, duplicate))
        api.poll(host, 50_000_000)
        assert api.latest(host, state_rx) is first
        assert api.stream_feedback(host) == first[0]
        send_imu(1, 2.)
        original = api.latest(host, imu_rx)
        assert original[3] == 1 and original[2]["angular_velocity"]["x"] == 1.
        send_imu(1, 3.)
        assert api.latest(host, imu_rx) is original
        send_imu(2, 4.)
        new = api.latest(host, imu_rx)
        assert new[0] > original[0] and new[3] == 2 and new[2]["angular_velocity"]["x"] == 4.
        token = api.prepare(host, seq_tx, {"data": [.125]})
        api.stream_submit(host, seq_tx, token, io["joint_command"]["fields"], time.monotonic() + 2.)
        receive(seq_rx)
    finally:
        _, attempted, error, pending, feedback_pair = api.stream_stop(host)
    assert attempted and not error and pending and pending[0][0] == 0
    assert feedback_pair == (first, new)
    idle()

    # Advance one ROS clock at a time so this pairing test has no dependency
    # on scheduler jitter or the relative arrival times of DDS packets.
    io["clocks"] = {"joint_state": "ros", "imu": "ros"}
    config.update(health_s=.8)

    def send_joint(sec):
        msg = joint_message(float(sec))
        msg["header"]["stamp"]["sec"] = sec
        api.publish(peer, state_tx, api.prepare(peer, state_tx, msg))
        api.poll(host, 50_000_000)

    send_joint(10)  # Seed the synthetic clock before binding the stream.
    api.stream_start(host, seq_tx, config, hz, 0., time.monotonic() + 5.)
    try:
        send_imu(10, 10.)
        pair = api.stream_sample(host)
        send_joint(11)
        send_joint(12)
        latest, reused = api.stream_sample(host)
        assert latest[2]["position"][0] == 12. and reused == pair[1]
        assert api.stream_feedback(host) == latest[0] > pair[0][0]
        send_imu(12, 12.)
        joint, imu = api.stream_sample(host)
        assert joint[2]["position"][0] == imu[2]["angular_velocity"]["x"] == 12.
        send_imu(13, 13.)
        reused, latest = api.stream_sample(host)
        assert reused == joint and latest[2]["angular_velocity"]["x"] == 13.
        time.sleep(.81)
        try:
            api.stream_feedback(host)
        except RuntimeError as exc:
            assert "sender health stale" in str(exc)
        else:
            raise AssertionError("a frozen feedback pair was renewed")
    finally:
        assert api.stream_stop(host)[-1] is None

# -- ROS 1 loopback ---------------------------------------------------


def _environment(tmp_path):
    pytest.importorskip("rosmaster.master")
    pytest.importorskip("rospy")
    pytest.importorskip("sensor_msgs.msg")
    pytest.importorskip("std_srvs.srv")
    env = {key: value for key, value in os.environ.items() if not key.startswith(("ROS_", "OMO_ROS_"))}
    env.update(ROS_IP="127.0.0.1", ROS_HOME=str(tmp_path), ROS_VERSION="1")
    return env


def test_ros1_loopback(tmp_path):
    subprocess.run([sys.executable, "-m", "tests.omo.test_ros_native_loops", "ros1-loopback"],
                   env=_environment(tmp_path), check=True, timeout=30)


def _messages():
    from genpy.dynamic import generate_dynamic

    package = sys.modules["example_msgs"] = ModuleType("example_msgs")
    msg = package.msg = sys.modules["example_msgs.msg"] = ModuleType("example_msgs.msg")
    fields = "time stamp\nstring[] name\nfloat64[] position\nfloat64[] velocity\nfloat64[] effort\n"
    msg.JointReport = generate_dynamic(
        "example_msgs/JointReport", fields + "bool healthy\nbool manual\nbool is_stopped\n",
    )["example_msgs/JointReport"]
    msg.JointCommand = generate_dynamic(
        "example_msgs/JointCommand", fields + "uint32 sequence\nfloat64[] stiffness\nfloat64[] damping\ntime measured\n",
    )["example_msgs/JointCommand"]
    return msg


@contextmanager
def _device(*, on_command=None):
    from rosmaster.master import Master

    master = Master(port=0)
    master.start()
    try:
        assert master.uri.startswith("http://127.0.0.1:")
        os.environ["ROS_MASTER_URI"] = master.uri
        os.environ["ROS_NAMESPACE"] = "/bench"
        import rospy
        from sensor_msgs.msg import Imu
        from std_srvs.srv import Trigger, TriggerResponse

        msg = _messages()
        rospy.init_node("driver", disable_signals=True, disable_rosout=True)
        joints = rospy.Publisher("joints", msg.JointReport, queue_size=1)
        imu = rospy.Publisher("imu", Imu, queue_size=1)
        commands = []
        stops = []
        driver = SimpleNamespace(commands=commands, stops=stops, names=["B", "A"], manual=False, paused=False,
                                 rospy=rospy, msg=msg, stamps=set())

        def receive(command):
            commands.append(command)
            if on_command is not None:
                on_command()

        driver.sink = rospy.Subscriber("targets", msg.JointCommand, receive, queue_size=10)

        # A legacy service can still be advertised. Stopping the OMO writer
        # must not implicitly call it or wait for the driver's stopped bit.
        def stop(_request):
            stops.append(True)
            return TriggerResponse(success=True)

        rospy.Service("stop", Trigger, stop)
        rospy.Service("status", Trigger, lambda _: TriggerResponse(success=True))

        def emit(_event):
            if driver.paused:
                return
            stamp = rospy.Time.now()
            driver.stamps.add(stamp.to_nsec())
            motion = Imu()
            motion.header.stamp = stamp
            motion.orientation.w = 1.
            imu.publish(motion)
            joints.publish(msg.JointReport(stamp, driver.names, [-.3, .2], [0., 0.], [0., 0.],
                                           True, driver.manual, bool(stops)))

        timer = rospy.Timer(rospy.Duration(.005), emit)
        try:
            yield driver
        finally:
            timer.shutdown()
            rospy.signal_shutdown("bench finished")
    finally:
        master.stop()


def _ros1_loopback_bench():
    with _device() as driver:
        commands, stops = driver.commands, driver.stops
        # Each physical session has its own process and ROS node.
        client = [sys.executable, "-m", "tests.omo.test_ros_native_loops", "ros1-loopback"]
        subprocess.run([*client, "live"], check=True, timeout=15)
        assert not stops and len(commands) == 1
        assert commands[0].name == ["B", "A"] and commands[0].sequence == 1
        assert list(commands[0].position) == pytest.approx([0., .1])
        subprocess.run([*client, "damping"], check=True, timeout=10)
        assert not stops and len(commands) >= 3, (stops, [c.sequence for c in commands])
        for command in commands[1:]:
            assert list(command.position) == pytest.approx([-.3, .2])
            assert list(command.stiffness) == [0., 0.]
            assert list(command.damping) == [.5, .5]


def _driver_profile():
    from tests.omo.support import _profile

    _messages()
    profile = _profile()
    io = profile.document["io"]
    io["joint_state"]["type"] = "example_msgs/msg/JointReport"
    for role in ("joint_state", "joint_command"):
        io[role]["fields"]["stamp"] = "stamp"
    return profile


def _end_output(port, sender):
    from tests.omo.conftest import stop

    frame = stop(target_id="demo")
    assert sender.tick(frame=frame) is frame
    # The test harness owns the lifecycle. The guard can now hand it back
    # without claiming to have measured the physical state of the device.
    assert sender.guard.phase == "releasing" and sender.guard.pending is None
    assert not sender.guard.stop_confirmed
    assert port._stream is None and port._publisher is None and port._watch is None


def _ros1_loopback_client(mode):
    from omo.adapter.manifest import _validate_profile
    from omo.real.graph import describe
    from omo.real.reader import read_ros
    from omo.real.ros_port import RosPort
    from omo.ros.ros1 import shutdown_ros1
    from tests.omo.conftest import control
    from tests.omo.support import _arm
    from tests.omo.test_live import _damping

    profile = _driver_profile()
    try:
        if mode == "damping":
            # No IMU, service or policy is needed for HIL damping.
            profile = _validate_profile(_damping(profile.document))
            with RosPort(profile, "demo", damping_only=True) as port:
                port.inspect_health()
                assert port.damp(profile.lifecycle.damping)
                port.detach_writer()
            return
        report = describe(profile)
        read_ros(report, timeout=2, samples=3)
        assert not report["differences"], report
        assert report["quality"]["pairs"] == 3
        with RosPort(profile, "demo") as port:
            assert [joint.position for joint in port.read().state.joints] == pytest.approx([.1, .3])
        with RosPort(profile, "demo", output=True) as port:
            sender = _arm(port)
            health, recording, stamp = port.sample()
            frame = control(target_id="demo", expires_at=time.monotonic() + .2)
            sender.tick(health, recording=recording, stamp=stamp, frame=frame)
            _end_output(port, sender)
    finally:
        shutdown_ros1()

# -- ROS 1 mapped loopback --------------------------------------------


_ROS1_MAPPED_RUN = [sys.executable, "-m", "tests.omo.test_ros_native_loops", "ros1-mapped"]
_CALIBRATION = "roscpp_calibration_stream"
_JOINT_STATE_STREAMS = ("roscpp_position_stream", "roscpp_fields_stream", _CALIBRATION)


@pytest.mark.parametrize("backend", ["rospy", "roscpp", "roscpp_stream", *_JOINT_STATE_STREAMS])
def test_ros1_mapped_loopback(tmp_path, backend):
    if backend != "rospy" and importlib.util.find_spec("omo._ros1_native") is None:
        pytest.skip("native ROS 1 extension is not built")
    subprocess.run([*_ROS1_MAPPED_RUN, "bench", backend], env=_environment(tmp_path), check=True, timeout=35)


def _ros1_mapped_profile(backend):
    from omo.adapter.manifest import _validate_profile

    doc = _driver_profile().document
    io = doc["io"]
    io["imu"] = None
    report = io.pop("joint_state")
    # No service or stop acknowledgement in this multi-topic profile.
    io["services"].pop("stop", None)
    report["fields"].pop("stopped", None)
    doc["protection"].pop("stop_receipt", None)
    io["inputs"] = {
        "hip": dict(report, joint="joint0", index=1),
        "knee": dict(deepcopy(report), joints=["joint1"], node="/bench/aux", topic="/bench/knee"),
        "pad": dict(sensor="pressure", size=1, field="fluid_pressure", node="/bench/aux",
                    topic="/bench/pad", type="sensor_msgs/msg/FluidPressure", fields={"stamp": "header.stamp"}),
    }
    command = io.pop("joint_command")
    io["outputs"] = {
        "hip": dict(command, joints=["joint0"]),
        "knee": dict(deepcopy(command), joints=["joint1"], node="/bench/aux", topic="/bench/knee_targets"),
    }
    if backend.endswith("_stream"):
        io["rates"]["command_hz"] = 100
        doc["protection"]["sender_watchdog"]["target_timeout_s"] = 1.
    if backend in _JOINT_STATE_STREAMS:
        del doc["limits"]["gains"]
    if backend == _CALIBRATION:
        doc["behaviors"]["hold"] = {
            "mode": "position_pd", "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": .5, "joint1": .8},
        }
    if backend in ("roscpp_fields_stream", _CALIBRATION):
        io["outputs"] = {"arm": dict(
            node="/bench/aux", topic="/bench/positions", type="sensor_msgs/msg/JointState",
            joints=["joint1", "joint0"], fields={"position": "position"},
        )}
    elif backend == "roscpp_position_stream":
        # Two feedback topics, one position packet in fixed vendor order.
        io["outputs"] = {"arm": dict(
            node="/bench/aux", topic="/bench/positions", type="sensor_msgs/msg/JointState",
            joints=["joint1", "joint0"], units=report["units"],
            fields=dict(stamp="header.stamp", name="name", position="position",
                        velocity="velocity", effort="effort"),
        )}
    elif backend == "roscpp_stream":
        io["inputs"]["hip"]["fields"]["meas_stamp"] = "stamp"
        for spec in io["outputs"].values():
            spec["fields"]["meas_stamp"] = "measured"
    return _validate_profile(doc)


def _check_commands(commands, periodic, name, position, gain):
    if periodic:
        assert len(commands) >= 3
        assert len({c.measured.to_nsec() for c in commands}) > 1
    else:
        assert len(commands) == 1 and commands[0].sequence == 1
    for i, command in enumerate(commands):
        assert command.name == [name]
        assert list(command.position) == pytest.approx([position])
        assert list(command.stiffness) == [gain]
        if i:
            assert command.sequence > commands[i - 1].sequence
            assert command.stamp > commands[i - 1].stamp
    return {c.sequence: [c.stamp.to_nsec(), c.measured.to_nsec()] for c in commands}


def _check_positions(commands):
    assert len(commands) >= 3
    for i, command in enumerate(commands):
        assert command.name == ["B", "A"]
        assert list(command.position) == pytest.approx([-.125, .225])
        assert list(command.velocity) == [-.5, .5]
        assert list(command.effort) == [-.75, .75]
        if i:
            assert command.header.stamp > commands[i - 1].header.stamp


def _check_position_only(commands):
    # The first joint is reversed, the second has a zero offset of +.1.
    # Require at least two transmissions per decision in the right order.
    updated = 0
    for command in commands:
        assert command.header.stamp.to_nsec() == 0
        assert not command.name and not command.velocity and not command.effort
        if command.position[0] == -.15625:
            updated += 1
            assert list(command.position) == pytest.approx([-.15625, .25625])
        else:
            assert not updated
            assert list(command.position) == pytest.approx([-.125, .225])
    assert updated >= 2 and len(commands) - updated >= 2


def _check_calibration(commands):
    # Only the reversed knee varies. The hip keeps its measured position, including its offset.
    assert len(commands) >= 3
    assert commands[0].position == pytest.approx([-.42, .2])
    for command in commands:
        assert not command.name and not command.velocity and not command.effort
        knee, hip = command.position
        assert -.451 <= knee <= -.419 and hip == pytest.approx(.2)
    assert any(command.position[0] < -.43 for command in commands)


def _receipt(joint):
    # ROS_HOME is a unique pytest directory shared by the three fixture processes.
    return Path(os.environ["ROS_HOME"]) / (joint + ".received")


def _auxiliary(backend):
    import rospy
    from sensor_msgs.msg import FluidPressure, JointState

    msg = _messages()
    rospy.init_node("aux", disable_signals=True, disable_rosout=True)
    knee = rospy.Publisher("knee", msg.JointReport, queue_size=1)
    pad = rospy.Publisher("pad", FluidPressure, queue_size=1)
    received = []
    if backend in _JOINT_STATE_STREAMS:
        topic, message = "positions", JointState
    else:
        topic, message = "knee_targets", msg.JointCommand

    def receive(command):
        received.append(command)
        if backend == "rospy":
            _receipt("knee").touch()

    sink = rospy.Subscriber(topic, message, receive, queue_size=10)

    def emit(_event):
        stamp = rospy.Time.now()
        # Deliberately different from joint B on the first driver's array.
        knee.publish(msg.JointReport(stamp, ["B"], [-.42], [0.], [0.], True, False, False))
        pressure = FluidPressure()
        pressure.header.stamp = stamp
        pressure.fluid_pressure = .125
        pad.publish(pressure)

    timer = rospy.Timer(rospy.Duration(.005), emit)
    try:
        print("ready", flush=True)
        assert sys.stdin.buffer.read(1) == b"q"
        if backend in _JOINT_STATE_STREAMS:
            if backend == _CALIBRATION:
                _check_calibration(received)
            elif backend == "roscpp_fields_stream":
                _check_position_only(received)
            else:
                _check_positions(received)
            headers = {}
        else:
            headers = _check_commands(received, backend == "roscpp_stream", "B", 0., 20.)
        print(json.dumps(list(headers.items())), flush=True)
    finally:
        timer.shutdown()
        sink.unregister()
        rospy.signal_shutdown("auxiliary finished")


def _ros1_mapped_periodic(port, sender, backend):
    from tests.omo.conftest import control, pd

    lease = SimpleNamespace(deadline=time.monotonic() + 5.)
    stream = sender.delegate(port, "position_pd", lease, None)
    assert stream is not None
    targets = None
    for sequence in (1, 2):
        if sequence == 2:
            # The native writers and all three subscriptions keep advancing
            # while the policy is idle between its two decisions.
            time.sleep(.1)
            assert port.stream_health().inputs_fresh
        if backend in _JOINT_STATE_STREAMS:
            q = .15625 if backend == "roscpp_fields_stream" and sequence == 2 else .125
            targets = [(name, pd(q_des=q, dq_des=.5, tau_ff=.75)) for name in ("joint0", "joint1")]
        health, raw, stamp = port.sample()
        state, _, _, _ = raw.cache.measured(raw, stamp, time.monotonic())
        assert state.measurements == {"pressure": (.125,)}
        assert [j.position for j in state.joints] == pytest.approx([.1, .42])
        sender.guard.tick(health)
        frame = control(sequence=sequence, targets=targets, target_id="demo", expires_at=time.monotonic() + .2)
        sender.guard.submit(frame)
        assert port.send(frame)
        assert sender.guard.pending is frame
        stream.collect(wait=True)
        assert sender.guard.pending is None
    assert stream.first > 2
    if backend == "roscpp_fields_stream":
        time.sleep(.08)  # Let the native writer repeat the updated position too.
    assert not stream.close()
    assert port._stream is None


def _ros1_mapped_client(backend):
    if backend == "rospy":
        # The isolated child exercises the portable fallback even on a native build.
        sys.modules["omo._ros1_native"] = None
    from omo.real.graph import describe
    from omo.real.reader import read_ros
    from omo.real.ros_port import RosPort
    from omo.real.samples import map_recording
    from omo.real.sender import latest_sample
    from omo.ros.ros1 import shutdown_ros1
    from tests.omo.conftest import control
    from tests.omo.support import _arm
    from tests.omo.test_live_calibration_stream import exercise_calibration

    periodic = backend.endswith("_stream")
    profile = _ros1_mapped_profile(backend)
    try:
        if backend == _CALIBRATION:
            with RosPort(profile.for_live("demo", calibration=True), "demo", output=True) as port:
                assert port._transport.native
                exercise_calibration(port, [.1, .42])
            return
        report = describe(profile)
        read_ros(report, timeout=2, samples=3)
        assert not report["differences"], report
        assert report["quality"]["pairs"] == 3
        report.update(action="inspect", device_id="demo")
        for sample in map_recording(profile, "demo", report):
            assert sample.measurements == {"pressure": (.125,)}
            assert [joint.position for joint in sample.joints] == pytest.approx([.1, .42])
        with RosPort(profile, "demo") as port:
            assert (port._stream is not None) == (backend != "rospy")
            assert port._publisher is None
            state = port.read().state
            assert state.imu is None and state.measurements == {"pressure": (.125,)}, state
            assert [item.name for item in state.inputs] == ["joint_state"]
            assert [joint.position for joint in state.joints] == pytest.approx([.1, .42])
        assert port._stream is None and not port.publish_attempted
        with RosPort(profile, "demo", output=True) as port:
            assert port._transport.native == (backend != "rospy")
            sender = _arm(port)
            if periodic:
                _ros1_mapped_periodic(port, sender, backend)
            else:
                health, recording, stamp = port.sample()
                sample, _, _, _ = latest_sample(profile, "demo", recording, stamp)
                assert sample.measurements == {"pressure": (.125,)}
                frame = control(target_id="demo", expires_at=time.monotonic() + .2)
                sender.tick(health, recording=recording, stamp=stamp, frame=frame)
                if backend == "rospy":
                    # publish() queues the single sample. Keep the fixture alive until
                    # both subscribers see it, or fail without sending a second frame.
                    deadline = time.monotonic() + 1.
                    for joint in ("hip", "knee"):
                        while not _receipt(joint).exists():
                            assert time.monotonic() < deadline, f"{joint} command did not arrive"
                            time.sleep(.001)
            _end_output(port, sender)
    finally:
        shutdown_ros1()


def _ros1_mapped_bench(backend):
    with _device(on_command=_receipt("hip").touch if backend == "rospy" else None) as driver:
        with subprocess.Popen([*_ROS1_MAPPED_RUN, "aux", backend], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as aux:
            try:
                assert aux.stdout.readline() == b"ready\n"
                subprocess.run([*_ROS1_MAPPED_RUN, "client", backend], check=True, timeout=20)
                aux.stdin.write(b"q")
                aux.stdin.flush()
                knee = dict(json.loads(aux.stdout.readline()))
                assert aux.wait(timeout=5) == 0
            finally:
                if aux.poll() is None:
                    aux.kill()
        assert not driver.stops
        if backend in _JOINT_STATE_STREAMS:
            assert not driver.commands
            return
        periodic = backend == "roscpp_stream"
        hip = _check_commands(driver.commands, periodic, "A", .1, 10.)
        common = hip.keys() & knee.keys()
        assert len(common) >= (2 if periodic else 1)
        assert all(hip[i] == knee[i] for i in common)
        if periodic:
            assert {measured for _, measured in hip.values()} <= driver.stamps

# -- ROS 1 stream -----------------------------------------------------


_ROS1_STREAM_RUN = [sys.executable, "-m", "tests.omo.test_ros_native_loops", "ros1-stream"]


def test_native_ros1_stream(tmp_path):
    if importlib.util.find_spec("omo._ros1_native") is None:
        pytest.skip("native ROS 1 extension is not built")
    subprocess.run(_ROS1_STREAM_RUN, env=_environment(tmp_path), check=True, timeout=45)


def _ros1_stream_driver():
    with _device() as driver:
        for case in ("normal", "order", "takeover", "graph", "slow_graph", "stale", "target", "lease", "disconnect"):
            commands = driver.commands
            commands.clear()
            driver.stops.clear()
            driver.names = ["B", "A"]
            driver.manual = driver.paused = False
            competing = None
            with subprocess.Popen([*_ROS1_STREAM_RUN, case], stdout=subprocess.PIPE, text=True) as child:
                try:
                    assert child.stdout.readline().strip() == "armed", case
                    if case == "order":
                        driver.names = ["A", "B"]
                    elif case == "takeover":
                        driver.manual = True
                    elif case == "graph":
                        competing = driver.rospy.Publisher("targets", driver.msg.JointCommand, queue_size=1)
                    elif case == "stale":
                        driver.paused = True
                    elif case == "disconnect":
                        driver.sink.unregister()
                    if case not in ("normal", "slow_graph"):
                        # Verify silence on the wire while the controller sleeps.
                        time.sleep(.25)
                        count = len(commands)
                        time.sleep(.07)
                        assert len(commands) == count, case
                    assert child.wait(timeout=6) == 0, case
                finally:
                    if child.poll() is None:
                        child.kill()
                    if competing is not None:
                        competing.unregister()
            assert len(commands) > 1, case
            assert not driver.stops, case
            measured = {c.measured.to_nsec() for c in commands}
            assert measured <= driver.stamps, case
            if case in ("normal", "slow_graph"):
                assert len(measured) > 2  # The stamp advances between the two policy offers.
            assert all(list(c.position) == pytest.approx([0., .1]) for c in commands)
            assert all(b.sequence > a.sequence and b.stamp > a.stamp for a, b in zip(commands, commands[1:], strict=False))


def _ros1_stream_controller(case):
    from omo.real.ros_port import RosPort
    from omo.ros.ros1 import shutdown_ros1
    from tests.omo.conftest import control
    from tests.omo.support import _arm

    profile = _driver_profile()
    profile.document["io"]["rates"]["command_hz"] = 500
    profile.document["io"]["joint_state"]["fields"]["meas_stamp"] = "stamp"
    profile.document["io"]["joint_command"]["fields"]["meas_stamp"] = "measured"
    profile.document["protection"]["sender_watchdog"]["target_timeout_s"] = .15 if case == "target" else 2.
    try:
        with RosPort(profile, "demo", output=True) as port:
            sender = _arm(port)
            if case == "stale":
                sender.guard.health_s = .1
            elif case in ("normal", "slow_graph", "lease", "target"):
                sender.guard.health_s = None
            assert port._transport.native and port._transport.ros1
            # A sender tick, including first-stage authority checks, must never
            # initiate Master discovery after the port has been armed.
            refresh = port._node.refresh_graph
            port._node.refresh_graph = Mock(side_effect=AssertionError("synchronous graph lookup"))
            lease = SimpleNamespace(deadline=time.monotonic() + (.15 if case == "lease" else 3.))
            stream = sender.delegate(port, "position_pd", lease, None)
            assert stream is not None

            def offer(index):
                health, _, _ = port.sample()
                sender.guard.tick(health)
                frame = control(sequence=index, target_id="demo", expires_at=time.monotonic() + .2)
                sender.guard.submit(frame)
                assert port.send(frame)
                assert sender.guard.pending is frame
                stream.collect(wait=True)
                assert sender.guard.pending is None
                return sender.guard.first_control_at

            first = offer(1)
            time.sleep(.05)
            assert port.stream_health().inputs_fresh
            print("armed", flush=True)
            if case in ("normal", "slow_graph"):
                if case == "slow_graph":
                    # Block a background check for longer than the former
                    # graph deadline while the real TCPROS links stay healthy.
                    started, resume = threading.Event(), threading.Event()

                    def delayed_check():
                        started.set()
                        resume.wait(2)

                    port._watch._verify = delayed_check
                    assert started.wait(.5)
                # No Python publication between decisions. Both headers and
                # feedback keep advancing while the policy is sleeping.
                time.sleep(.95)
                offer(2)
                if case == "slow_graph":
                    resume.set()
                elapsed = sender.guard._sent_at - first
                writes = stream.first - 1
                print(f"ROS 1 periodic sender: {writes} intervals, {writes / elapsed:.2f} Hz", file=sys.stderr)
                assert writes > 200 and not stream.closed
                _end_output(port, sender)
                assert stream.closed and not stream.error
            else:
                time.sleep(.4)
                expected = {
                    "order": "joint order", "takeover": "manual takeover", "stale": "stale",
                    "target": "command expired since first publish", "lease": "control link lost",
                }.get(case, "writer revoked")
                assert expected in stream.close(), (case, stream.error)
            port._node.refresh_graph.assert_not_called()
            port._node.refresh_graph = refresh
            if case not in ("normal", "slow_graph"):
                port.detach_writer()
    finally:
        shutdown_ros1()

# -- ROS 1 receive ----------------------------------------------------


def test_native_ros1_receive(tmp_path):
    if importlib.util.find_spec("omo._ros1_native") is None:
        pytest.skip("native ROS 1 extension is not built")
    subprocess.run([sys.executable, "-m", "tests.omo.test_ros_native_loops", "ros1-receive"],
                   env=_environment(tmp_path), check=True, timeout=30)


def _ros1_receive_exercise(node, rospy):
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
    logging = __import__("logging")
    args = sys.argv[1:]
    if not args:
        raise SystemExit("usage: test_ros_native_loops <mode> [arguments]")
    mode, rest = args[0], args[1:]
    if mode == "ros2-mapped":
        _root = Path(__file__).resolve().parents[2]
        sys.path[:0] = [str(_root / "src"), str(_root)]
        for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "ROS_AUTOMATIC_DISCOVERY_RANGE",
                    "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE", "CYCLONEDDS_URI"):
            os.environ.pop(key, None)
        domains = [str(i) for i in range(1, 101) if str(i) != os.environ.get("ROS_DOMAIN_ID")]
        with tempfile.TemporaryDirectory() as workspace:
            os.environ.update(ROS_DOMAIN_ID=secrets.choice(domains), ROS_LOCALHOST_ONLY="1",
                              OMO_ROS_VERSION="2", ROS_VERSION="2", ROS_HOME=workspace,
                              ROS_LOG_DIR=workspace, SKIP_DEFAULT_XML="1")
            _mapped_run(rest[0], rest[1])
    elif mode == "ros2-stream":
        if not __debug__:
            raise RuntimeError("ROS integration tests require Python assertions")
        if rest[0]:
            sys.path.insert(0, rest[0])
        for key in (
            "ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "ROS_AUTOMATIC_DISCOVERY_RANGE",
            "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE", "CYCLONEDDS_URI",
        ):
            os.environ.pop(key, None)
        domains = [str(i) for i in range(1, 101) if str(i) != os.environ.get("ROS_DOMAIN_ID")]
        with tempfile.TemporaryDirectory() as workspace:
            os.environ.update(ROS_DOMAIN_ID=secrets.choice(domains), ROS_LOCALHOST_ONLY="1",
                              ROS_HOME=workspace, ROS_LOG_DIR=workspace, SKIP_DEFAULT_XML="1")
            _stream_exercise()
    elif mode == "ros1-loopback":
        if rest:
            _ros1_loopback_client(rest[0])
        else:
            logging.getLogger("rosout")
            _ros1_loopback_bench()
    elif mode == "ros1-mapped":
        logging.getLogger("rosout")
        command = rest[0]
        if command == "bench":
            _ros1_mapped_bench(rest[1])
        else:
            assert os.environ["ROS_MASTER_URI"].startswith("http://127.0.0.1:")
            if command == "aux":
                _auxiliary(rest[1])
            elif command == "client":
                _ros1_mapped_client(rest[1])
    elif mode == "ros1-stream":
        if rest:
            _ros1_stream_controller(rest[0])
        else:
            logging.getLogger("rosout")
            _ros1_stream_driver()
    elif mode == "ros1-receive":
        logging.getLogger("rosout")
        from omo.ros.ros1_native import open_ros1_node
        with _device() as driver:
            driver.paused = True
            reader = open_ros1_node("omo_receive")
            try:
                _ros1_receive_exercise(reader, driver.rospy)
            finally:
                reader.destroy_node()
                reader.api.shutdown()
    else:
        raise SystemExit(f"unknown mode {mode!r}")
