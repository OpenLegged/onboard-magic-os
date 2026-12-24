"""ROS 2 native transport, live mappings and a fictional two-joint driver on localhost."""

import importlib.util
import os
import secrets
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from enum import IntEnum
from functools import partial
from pathlib import Path
from types import SimpleNamespace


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
    subprocess.run([sys.executable, "-I", "-B", str(Path(__file__).resolve()), str(Path(spec.origin).parent), case],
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


def _profile(prefix, *, receipt, imu, calibration=False):
    from omo.adapter.manifest import _validate_profile
    from tests.omo.test_ros_port import _profile as device_profile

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


def _exercise(api, driver, readers, profile):
    from omo.real.graph import describe
    from omo.real.reader import read_ros
    from omo.real.ros_port import RosPort
    from omo.real.samples import map_recording
    from tests.omo.conftest import control
    from tests.omo.test_ros_cpp_loop import _wait
    from tests.omo.test_ros_port import _arm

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

    profile = _profile(prefix, receipt=True, imu=True, calibration=True).for_live("demo", calibration=True)
    with RosPort(profile, "demo", output=True) as port:
        assert port._transport.native and len(port._subscriptions) == 2
        for spec in profile.document["io"]["outputs"].values():
            _wait(lambda spec=spec: port._node.get_subscriptions_info_by_topic(spec["topic"]), spec["topic"])
        exercise_calibration(port, [.1, .4])


def _stream_profile(prefix, names, case):
    from omo.adapter.manifest import _validate_profile
    from tests.omo.test_ros_port import _profile as device_profile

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
                joints=[name], units=joint["units"], effort_mode="zero",
                fields=dict(stamp="header.stamp", name="name", position="position",
                            velocity="velocity", effort="effort"),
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


def _periodic(api, driver, prefix, count, case):
    from omo.real.ros_port import RosPort
    from tests.omo.conftest import control, pd
    from tests.omo.test_ros_cpp_loop import _wait
    from tests.omo.test_ros_port import _arm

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
    from tests.omo.test_ros_cpp_loop import _wait
    from tests.omo.test_ros_port import _arm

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


def _run():
    import omo

    omo.__path__.append(sys.argv[1])
    from omo import _ros_native as api
    from omo.real import reader, ros_port
    from omo.ros.native import open_node

    _native_only_sdk()
    reader.open_node = ros_port.open_node = partial(open_node, local=True)
    prefix = "mapped_" + secrets.token_hex(8)
    driver = api.open_node(prefix, "/", True)
    if sys.argv[2] in ("selectors", "constants"):
        _selectors(api, driver, prefix, constants=sys.argv[2] == "constants")
        return
    counts = {"stream": 22, "single": 1, "position": 2, "fields": 2}
    if sys.argv[2] in counts:
        _periodic(api, driver, prefix, counts[sys.argv[2]], sys.argv[2])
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
            if sys.argv[2] == "calibration":
                _calibrate(prefix)
                return
            for receipt, imu in ((False, False), (True, True)):
                _exercise(api, driver, readers, _profile(prefix, receipt=receipt, imu=imu))
        finally:
            done.set()
            worker.result()


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(root / "src"), str(root)]
    for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "ROS_AUTOMATIC_DISCOVERY_RANGE",
                "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE", "CYCLONEDDS_URI"):
        os.environ.pop(key, None)
    domains = [str(i) for i in range(1, 101) if str(i) != os.environ.get("ROS_DOMAIN_ID")]
    with tempfile.TemporaryDirectory() as workspace:
        os.environ.update(ROS_DOMAIN_ID=secrets.choice(domains), ROS_LOCALHOST_ONLY="1",
                          OMO_ROS_VERSION="2", ROS_VERSION="2", ROS_HOME=workspace,
                          ROS_LOG_DIR=workspace, SKIP_DEFAULT_XML="1")
        _run()
