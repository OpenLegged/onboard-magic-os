"""Optional integration test with real rospy and a private, ephemeral ROS Master.

Run in a ROS 1 Python environment. No process uses an existing master, any
installed driver, the user's ROS log directory, or the machine's network address.
"""

import logging
import os
import subprocess
import sys
from contextlib import contextmanager
from types import ModuleType, SimpleNamespace

import pytest

from omo import _clock as time


def _environment(tmp_path):
    pytest.importorskip("rosmaster.master")
    pytest.importorskip("rospy")
    pytest.importorskip("sensor_msgs.msg")
    pytest.importorskip("std_srvs.srv")
    env = {key: value for key, value in os.environ.items() if not key.startswith(("ROS_", "OMO_ROS_"))}
    env.update(ROS_IP="127.0.0.1", ROS_HOME=str(tmp_path), ROS_VERSION="1")
    return env


def test_ros1_loopback(tmp_path):
    subprocess.run([sys.executable, "-m", "tests.omo.test_ros1_loopback"],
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


def _bench():
    with _device() as driver:
        commands, stops = driver.commands, driver.stops
        # Each physical session has its own process and ROS node.
        client = [sys.executable, "-m", "tests.omo.test_ros1_loopback"]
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
    from tests.omo.test_ros_port import _profile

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


def _client(mode):
    from omo.adapter.manifest import _validate_profile
    from omo.real.graph import describe
    from omo.real.reader import read_ros
    from omo.real.ros_port import RosPort
    from omo.ros.ros1 import shutdown_ros1
    from tests.omo.conftest import control
    from tests.omo.test_live import _damping
    from tests.omo.test_ros_port import _arm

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


if __name__ == "__main__":
    if sys.argv[1:]:
        _client(sys.argv[1])
    else:
        # The embedded Master imports rosgraph before the OMO runtime starts.
        logging.getLogger("rosout")
        _bench()
