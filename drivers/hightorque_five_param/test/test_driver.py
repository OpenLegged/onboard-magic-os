#!/usr/bin/env python3
"""Exercise only the namespaced mock in driver.test."""

import time
import unittest

import rospy
import rostest
from hightorque_five_param.msg import JointCommand
from std_msgs.msg import Bool, UInt32

# Physical order by (serial_id, motor_id), independent of the driver's table.
MOTORS = (
    "L_low_foot", "L_up_foot", "L_calf", "L_hip_pitch", "L_hip_roll", "L_hip_yaw",
    "R_low_foot", "R_up_foot", "R_calf", "R_hip_pitch", "R_hip_roll", "R_hip_yaw",
    "L_shoulder", "L_arm_1", "L_arm_2", "L_wrist",
    "R_shoulder", "R_arm_1", "R_arm_2", "R_wrist",
    "Head_Yaw", "Head_Pitch",
)
FIELDS = ("position", "velocity", "effort", "kp", "kd")


def frame(count, offset=0):
    msg = JointCommand()
    msg.header.stamp = rospy.Time.now()
    msg.name = list(reversed(MOTORS[:count]))
    # Binary fractions also round-trip through the SDK's float fields.
    x = [(offset + i + 1) / 1024 for i in range(count)]
    msg.position = x
    msg.velocity = [-2 * v for v in x]
    msg.effort = [3 * v for v in x]
    msg.kp = [2 + v for v in x]
    msg.kd = [0.125 + v for v in x]
    return msg


def invalid_frames(count):
    # Keep each field distinct from the last good command, even at the first slot.
    for label in ("zero stamp", "stale", "future", "repeated"):
        yield label, frame(count, 30)
    yield "missing motor", frame(count - 1, 30)
    yield "other mode", frame(20 if count == 22 else 22, 30)
    msg = frame(count, 30)
    msg.effort.pop()
    yield "short array", msg
    for label, field, value in (
        ("duplicate", "name", MOTORS[count - 1]),
        ("unknown", "name", "unknown_motor"),
        ("NaN", "position", float("nan")),
        ("infinity", "velocity", float("inf")),
        ("negative kp", "kp", -1.0),
        ("negative kd", "kd", -1.0),
        ("excessive kp", "kp", 101.0),
    ):
        msg = frame(count, 30)
        getattr(msg, field)[-1] = value
        yield label, msg


class DriverTest(unittest.TestCase):
    def wait(self, predicate, description, timeout=1.0):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline or rospy.is_shutdown():
                self.fail("Timed out waiting for " + description)
            time.sleep(0.003)

    def setUp(self):
        mock = "hightorque_five_param/"
        self.count = 22 if rospy.get_param(mock + "include_head") else 20
        self.stops = None
        self.applied = []
        self.command = rospy.Publisher("command", JointCommand, queue_size=1)
        self.feedback = rospy.Publisher(mock + "feedback", Bool, queue_size=1)
        self.state = rospy.Subscriber(mock + "stops", UInt32, self.on_stop)
        self.output = rospy.Subscriber(mock + "applied", JointCommand, self.applied.append)
        self.wait(lambda: self.stops is not None and self.command.get_num_connections()
                  and self.feedback.get_num_connections() and self.output.get_num_connections(),
                  "mock connections", 5)

    def on_stop(self, msg):
        self.stops = msg.data

    def assert_silent(self, previous):
        time.sleep(0.04)
        self.assertEqual(len(self.applied), previous, "unexpected applied command")

    def start_command(self):
        self.applied.clear()
        valid = frame(self.count)
        self.sent_at = time.monotonic()
        self.command.publish(valid)
        self.wait(lambda: self.applied, "first applied command")
        self.check_applied(valid)
        return valid

    def check_applied(self, valid):
        for actual in self.applied:
            self.assertEqual(tuple(actual.name), MOTORS)
            for field in FIELDS:
                expected = list(reversed(getattr(valid, field))) + [0.0] * (22 - self.count)
                self.assertEqual(list(getattr(actual, field)), expected, field)

    def test_driver(self):
        self.assertEqual(self.stops, 0)
        stale = frame(self.count, 30)
        stale.header.stamp -= rospy.Duration(2)
        self.command.publish(stale)
        self.assert_silent(0)

        # No startup handshake. The mock only answers explicit polls while
        # idle. The command lifetime includes its delay before publication.
        delayed = frame(self.count)
        time.sleep(0.18)  # Longer than the 150 ms feedback timeout.
        self.command.publish(delayed)
        self.wait(lambda: self.applied, "delayed first command", 0.1)
        self.wait(lambda: self.stops == 1, "remaining stamp lifetime", 0.14)
        self.check_applied(delayed)
        self.assert_silent(1)

        # Recover directly from a timeout. Replaying the expired packet
        # cannot restart the stream, a newly stamped command can.
        self.command.publish(delayed)
        self.assert_silent(1)
        self.start_command()
        self.wait(lambda: self.stops == 2, "command watchdog")
        self.assertGreater(time.monotonic() - self.sent_at, 0.20, "premature command timeout")
        self.assert_silent(1)

        self.start_command()
        self.feedback.publish(False)
        deadline = time.monotonic() + 1.0
        while self.stops == 2 and time.monotonic() < deadline:
            # Keep the command watchdog fed so only a feedback loss can trip.
            self.command.publish(frame(self.count))
            time.sleep(0.02)
        self.assertEqual(self.stops, 3, "lost feedback did not stop output")
        time.sleep(0.02)  # Drain writes in flight on the second TCP connection.
        before = len(self.applied)
        self.command.publish(frame(self.count))
        self.assert_silent(before)
        self.feedback.publish(True)
        self.assert_silent(before)
        self.assertEqual(self.stops, 3, "repeated stop while idle")

        for case, bad in invalid_frames(self.count):
            with self.subTest(case=case):
                stops = self.stops
                valid = self.start_command()
                buffered = frame(self.count, 60)
                now = rospy.Time.now()
                bad.header.stamp = {
                    "zero stamp": rospy.Time(),
                    "stale": now - rospy.Duration(2),
                    "future": now + rospy.Duration(2),
                    "repeated": valid.header.stamp,
                }.get(case, now)
                self.command.publish(bad)
                # A silently dropped frame would only time out after 250 ms.
                self.wait(lambda stops=stops: self.stops == stops + 1, "immediate malformed frame rejection", 0.18)
                self.command.publish(buffered)  # Valid payload, generated before the fault.
                self.assert_silent(1)
                self.check_applied(valid)  # No partial replacement, even for a bad last slot.

        self.start_command()  # The final fault must also allow fresh commands.


if __name__ == "__main__":
    rospy.init_node("test_driver")
    rostest.rosrun("hightorque_five_param", "five_param_mock", DriverTest)
