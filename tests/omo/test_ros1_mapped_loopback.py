"""ROS 1 integration with two synthetic driver nodes on a private loopback Master."""
import importlib.util
import json
import logging
import os
import subprocess
import sys
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest

from omo import _clock as time
from tests.omo.test_ros1_loopback import (
    _device,
    _driver_profile,
    _end_output,
    _environment,
    _messages,
)

_RUN = [sys.executable, "-m", "tests.omo.test_ros1_mapped_loopback"]
_CALIBRATION = "roscpp_calibration_stream"
_JOINT_STATE_STREAMS = ("roscpp_position_stream", "roscpp_fields_stream", _CALIBRATION)


@pytest.mark.parametrize("backend", ["rospy", "roscpp", "roscpp_stream", *_JOINT_STATE_STREAMS])
def test_ros1_mapped_loopback(tmp_path, backend):
    if backend != "rospy" and importlib.util.find_spec("omo._ros1_native") is None:
        pytest.skip("native ROS 1 extension is not built")
    subprocess.run([*_RUN, "bench", backend], env=_environment(tmp_path), check=True, timeout=35)


def _profile(backend):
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
            joints=["joint1", "joint0"], units=report["units"], effort_mode="feedforward",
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


def _periodic(port, sender, backend):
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


def _client(backend):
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
    from tests.omo.test_live_calibration_stream import exercise_calibration
    from tests.omo.test_ros_port import _arm

    periodic = backend.endswith("_stream")
    profile = _profile(backend)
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
                _periodic(port, sender, backend)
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


def _bench(backend):
    with _device(on_command=_receipt("hip").touch if backend == "rospy" else None) as driver:
        with subprocess.Popen([*_RUN, "aux", backend], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as aux:
            try:
                assert aux.stdout.readline() == b"ready\n"
                subprocess.run([*_RUN, "client", backend], check=True, timeout=20)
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


if __name__ == "__main__":
    logging.getLogger("rosout")
    if sys.argv[1] == "bench":
        _bench(sys.argv[2])
    else:
        assert os.environ["ROS_MASTER_URI"].startswith("http://127.0.0.1:")
        if sys.argv[1] == "aux":
            _auxiliary(sys.argv[2])
        elif sys.argv[1] == "client":
            _client(sys.argv[2])
