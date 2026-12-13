"""Dynamic position-PD gain declarations and native substep output parity."""

import unittest

import numpy as np

from botlab import PolicyController, Robot, constant
from botlab import _host as botlab_host
from botlab._runtime._processors._output import PDProcessor


def f32(values):
    return np.asarray(values, dtype=np.float32)


class DynamicPdDeclarationTest(unittest.TestCase):
    def setUp(self):
        botlab_host.project_state().reset(".")
        self.robot = Robot("robot.xml", config={
            "actionDimension": 2, "jointQposOffset": 7, "jointQvelOffset": 6,
            "kp": [10, 20], "kd": [1, 2], "effortLimit": [100, 100],
        })

    def tearDown(self):
        botlab_host.project_state().reset()

    def test_signal_gains_are_connected_to_explicit_pd_inputs(self):
        controller = PolicyController(
            self.robot, target=constant([1, 2]).action(),
            kp=constant([30, 40]), kd=constant([3, 4]),
        )
        plan = controller.plan
        pd = next(node for node in plan["nodes"] if node["type"] == "proc-pd")
        self.assertEqual(pd["data"]["kpsInputSlot"], 3)
        self.assertEqual(pd["data"]["kdsInputSlot"], 4)
        self.assertEqual(pd["data"]["kps"]["field"], "kp")
        edges = [edge for edge in plan["edges"] if edge["target"] == pd["id"]]
        self.assertEqual([edge["targetPort"] for edge in edges], [f"in-{i}" for i in range(5)])

    def test_dynamic_kd_does_not_add_an_unused_kp_input(self):
        plan = PolicyController(
            self.robot, target=constant([1, 2]).action(), kp=50, kd=constant([3, 4]),
        ).plan
        pd = next(node for node in plan["nodes"] if node["type"] == "proc-pd")
        self.assertNotIn("kpsInputSlot", pd["data"])
        self.assertEqual(pd["data"]["kdsInputSlot"], 3)
        self.assertEqual(pd["data"]["kps"], [50, 50])

    def test_static_plans_keep_the_existing_three_input_contract(self):
        plan = PolicyController(
            self.robot, target=constant([1, 2]).action(), kp=50, kd=[1, 2],
        ).plan
        pd = next(node for node in plan["nodes"] if node["type"] == "proc-pd")
        self.assertNotIn("kpsInputSlot", pd["data"])
        self.assertNotIn("kdsInputSlot", pd["data"])
        self.assertEqual(len([edge for edge in plan["edges"] if edge["target"] == pd["id"]]), 3)
        self.assertEqual(pd["data"]["kps"], [50, 50])
        self.assertEqual(pd["data"]["kds"], [1, 2])


class DynamicPdProcessorTest(unittest.TestCase):
    def setUp(self):
        self.config = dict(pdType="position", kps=[10, 20], kds=[1, 2],
                           effortLimit=[100, 100], kpsInputSlot=3, kdsInputSlot=4)
        self.processor = PDProcessor()
        self.processor.init(self.config, [2, 2, 2, 2, 2])
        self.inputs = [f32([1, 2]), f32([0, 0]), f32([1, 1]), f32([30, 40]), f32([3, 4])]

    def test_updates_native_torque_and_owned_substep_gain_views(self):
        before = self.processor.get_substep_pd()
        self.processor.compute(self.inputs)
        np.testing.assert_array_equal(self.processor.output_buffers[0], [27, 76])
        first = self.processor.get_substep_pd()
        self.assertIs(before["kps"], first["kps"])
        self.assertIs(before["kds"], first["kds"])
        self.assertIsNot(first["kps"], self.inputs[3])
        self.inputs[3][:] = 0
        self.inputs[4][:] = 1
        np.testing.assert_array_equal(first["kps"], [30, 40])
        self.processor.compute(self.inputs)
        np.testing.assert_array_equal(self.processor.output_buffers[0], [-1, -1])
        self.assertIs(first["kps"], self.processor.get_substep_pd()["kps"])
        np.testing.assert_array_equal(first["kps"], [0, 0])

    def test_invalid_gain_is_rejected_before_either_gain_changes(self):
        for bad in [-1, np.nan, np.inf]:
            with self.subTest(bad=bad):
                self.inputs[4][1] = bad
                with self.assertRaisesRegex(ValueError, r"kds input\[1\] must be finite and >= 0"):
                    self.processor.compute(self.inputs)
                np.testing.assert_array_equal(self.processor.get_substep_pd()["kps"], [10, 20])
                np.testing.assert_array_equal(self.processor.get_substep_pd()["kds"], [1, 2])

    def test_rejects_disconnected_or_wrong_dimension_gain_inputs(self):
        for slot in [None, 0, 2, 3.5, "3", 6]:
            with self.subTest(slot=slot):
                with self.assertRaisesRegex(ValueError, "kpsInputSlot"):
                    PDProcessor().init(dict(self.config, kpsInputSlot=slot), [2, 2, 2, 2, 2])
        with self.assertRaisesRegex(ValueError, "exactly 2"):
            PDProcessor().init(self.config, [2, 2, 2, 1, 2])
        with self.assertRaisesRegex(ValueError, "Missing kds input"):
            self.processor.compute(self.inputs[:4])
        self.inputs[3] = f32([1])
        with self.assertRaisesRegex(ValueError, "kps input must contain exactly 2"):
            self.processor.compute(self.inputs)


if __name__ == "__main__":
    unittest.main()
