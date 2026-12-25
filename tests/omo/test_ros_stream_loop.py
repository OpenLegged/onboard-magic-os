"""Native periodic writer exercised only against synthetic, localhost ROS 2 peers."""

import importlib.util
import os
import secrets
import subprocess
import sys
import tempfile
import time
from pathlib import Path


def test_native_periodic_loop():
    import pytest

    spec = importlib.util.find_spec("omo._ros_native")
    if spec is None:
        pytest.skip("native ROS 2 extension is not built")
    subprocess.run(
        [sys.executable, "-I", "-B", str(Path(__file__).resolve()), str(Path(spec.origin).parents[1])],
        check=True, timeout=35,
    )


def _wait(probe, description):
    until = time.monotonic() + 5
    while not (result := probe()):
        if time.monotonic() >= until:
            raise AssertionError(f"timeout waiting for {description}")
        time.sleep(.01)
    return result


def _exercise():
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
        _wait(lambda: api.count(publisher, writer) == 1, topic)
        for pubs, node in ((True, host_name if output else peer_name), (False, peer_name)):
            if not pubs and not output:
                continue
            _wait(lambda pubs=pubs, node=node: [p[:3] for p in api.graph(host, topic, pubs)]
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
        _wait(lambda: api.poll(host, 100_000_000) == state_rx, "synthetic feedback")
        return msg["header"]["stamp"]

    def receive(reader, test=lambda msg: True):
        def poll():
            if api.poll(peer, 100_000_000) == reader:
                payload = api.latest(peer, reader)[2]
                if test(payload):
                    return payload
        return _wait(poll, "a matching periodic publication")

    def idle():
        # Allow an in-flight DDS sample to arrive after the publishing thread joins.
        _wait(lambda: api.poll(peer, 50_000_000) is None, "publisher drain")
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
    _wait(lambda: api.poll(host, 100_000_000) == state_rx, "inspection handoff")
    config["inspection"] = {"joint_state": inspected}
    recorder = api.open_node(prefix + "_recorder", "/", True)
    api.endpoint(recorder, False, joint_type, command["topic"], 1, False, False)
    _wait(lambda: api.count(host, tx) == 2, "recorder discovery")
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

        assert "joint order" in _wait(fault, "order fault")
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


if __name__ == "__main__":
    # Can run standalone on a ROS board without pytest.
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
