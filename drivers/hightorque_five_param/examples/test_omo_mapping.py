"""Offline fixture. Run from the OMO checkout without a ROS node or device.

    PYTHONPATH=src python -m unittest discover -s drivers/hightorque_five_param/examples
"""

import unittest
from dataclasses import replace
from pathlib import Path

from omo._errors import AdapterError
from omo.adapter import load_manifest, validate_manifest
from omo.adapter.manifest import read_yaml
from omo.contract import POSITION_PD, CommandFrame, PositionPd
from omo.real.commands import CommandEncoder
from omo.real.graph import describe
from omo.real.mapped_inputs import InputMap
from omo.real.mapped_outputs import output_endpoints
from omo.real.samples import _joints

HERE = Path(__file__).resolve().parent
DEVICE = "offline-fixture"
DRIVER = "/hightorque/five_param/driver"
# Expected wire order is independent of both message arrival and target order.
MOTORS = [
    "L_hip_yaw", "L_hip_roll", "L_hip_pitch", "L_calf", "L_up_foot", "L_low_foot",
    "L_shoulder", "L_arm_1", "L_arm_2", "L_wrist",
    "R_hip_yaw", "R_hip_roll", "R_hip_pitch", "R_calf", "R_up_foot", "R_low_foot",
    "R_shoulder", "R_arm_1", "R_arm_2", "R_wrist",
]
HEAD = ["Head_Yaw", "Head_Pitch"]


def fixture():
    # Complete only the encoder's calibration inputs, in memory. Never persist them.
    doc = read_yaml(HERE / "config/sim2real.yaml")
    doc["calibration"].update(device_id=DEVICE, version="fixture", imu={
        "sensor_to_body_wxyz": [1, 0, 0, 0],
        "gyro_bias_rad_s": [0, 0, 0],
        "accel_bias_m_s2": [0, 0, 0],
    })
    return validate_manifest(doc)


class FiveParameterMapping(unittest.TestCase):
    def test_example_has_no_live_authority(self):
        profile = load_manifest(HERE)
        self.assertIsNone(profile.calibration)
        self.assertEqual(profile.lifecycle.on_start, ())
        self.assertEqual(profile.lifecycle.on_stop, ())
        self.assertFalse(profile.document["io"].get("services"))
        self.assertFalse(profile.ready)
        self.assertEqual(profile.document["io"]["rates"], {"control_hz": 50, "command_hz": 200})
        self.assertEqual(set(profile.command_fields), {"position", "velocity", "effort", "kp", "kd"})
        with self.assertRaisesRegex(AdapterError, "calibration"):
            CommandEncoder(profile).prepare(DEVICE, POSITION_PD)

    def test_22_inputs_and_one_named_command(self):
        profile = fixture()
        report = describe(profile)
        self.assertFalse(report["output_enabled"])
        self.assertEqual(report["differences"], [])
        self.assertTrue(report["receipt_clock"])
        endpoints = report["endpoints"]
        readers = {ep["name"]: ep for ep in endpoints if ep["direction"] == "read"}
        self.assertEqual(len(readers), 23)
        self.assertEqual(readers["/imu/data"]["node"], "/yesense_imu_node")
        self.assertEqual(readers["/imu/data"]["type"], "sensor_msgs/msg/Imu")
        writer, = [ep for ep in endpoints if ep["direction"] == "write"]
        self.assertEqual(writer["node"], DRIVER)
        self.assertEqual(writer["name"], "/hightorque/five_param/command")
        self.assertEqual(writer["type"], "hightorque_five_param/msg/JointCommand")
        io, layout = profile.document["io"], profile.document["joints"]
        messages = {}
        for i, motor in enumerate(MOTORS + HEAD, 1):
            ep = readers[f"/livelybot_real_real/{motor}_controller/state"]
            self.assertEqual((ep["node"], ep["type"]), (DRIVER, "livelybot_serial/msg/MotorState"))
            messages[ep["role"]] = {"pos": i / 100, "vel": i / 10, "tau": -i / 20}
        received = {role: 1 + i / 10000 for i, role in enumerate(reversed(messages))}
        mapping = InputMap(endpoints, layout["vendor_map"])
        state, sensors, _ = mapping.assemble(messages, received, receipt=True, max_skew=0.02)
        self.assertEqual(state["name"], MOTORS)
        self.assertEqual(sensors, {
            "head_yaw_joint": (0.21, 2.1, -1.05),
            "head_pitch_joint": (0.22, 2.2, -1.1),
        })
        # Round-trip distinct position, velocity and feedforward values through the
        # coordinate transform. Different gains in every slot detect reordering.
        joints = _joints(state, io["joint_state"], layout, profile.calibration["joints"])
        targets = [(q.name, PositionPd(q.position, q.velocity, 10.0 + i, i / 100, q.effort, -5.0, 5.0))
                   for i, q in enumerate(joints, 1)]
        # Check the reference motor signs separately. An erroneous transform
        # applied in both directions would otherwise cancel on round-trip.
        direction = (1, 1, -1, -1, 1, 1, 1, -1, -1, -1, -1, 1, -1, 1, -1, 1, -1, -1, -1, 1)
        offsets = (0,) * 6 + (1.95, -1.57, 0, -1.57) + (0,) * 6 + (1.95, 1.57, 0, -1.57)
        for j, q in enumerate(joints):
            self.assertAlmostEqual(q.position, direction[j] * (j + 1) / 100 - offsets[j])
            self.assertAlmostEqual(q.velocity, direction[j] * (j + 1) / 10)
            self.assertAlmostEqual(q.effort, -direction[j] * (j + 1) / 20)
        frame = CommandFrame(DEVICE, 1, "offline", "test", "encode", 1, 1.04,
                             targets=tuple(reversed(targets)))
        encoder = CommandEncoder(profile)
        plans, _, _ = encoder.native_outputs(DEVICE, POSITION_PD, state, output_endpoints(io))
        self.assertEqual(len(plans), 1)
        self.assertTrue(all(part[4] for part in plans[0][2]))
        # Supply four consecutive publication headers for one 50 Hz policy frame.
        # This checks the encoding contract, not scheduling or ROS transport.
        for i in range(4):
            stamp = {"sec": 1, "nanosec": i * 5_000_000}
            packets = encoder(frame, joint_state=state, stamp=stamp, sequence=101 + i)
            self.assertEqual(list(packets), ["outputs.motors"])
            packet = packets["outputs.motors"]
            self.assertEqual(set(packet), {"header", "name", "position", "velocity", "effort", "kp", "kd"})
            self.assertEqual(packet["header"], {"stamp": stamp, "seq": 101 + i})
            self.assertEqual(packet["name"], MOTORS)
            for field in ("position", "velocity", "effort", "kp", "kd"):
                self.assertEqual(len(packet[field]), 20)
            for j in range(20):
                for field in ("position", "velocity", "effort"):
                    self.assertAlmostEqual(packet[field][j], state[field][j])
                self.assertEqual(packet["kp"][j], 11.0 + j)
                self.assertEqual(packet["kd"][j], (j + 1) / 100)
        with self.assertRaisesRegex(AdapterError, "cover each"):
            encoder(replace(frame, targets=frame.targets[:-1]), joint_state=state, stamp=stamp, sequence=105)


if __name__ == "__main__":
    unittest.main()
