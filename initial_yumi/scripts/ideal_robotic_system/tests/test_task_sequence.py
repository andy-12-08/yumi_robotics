import unittest

from ideal_robotic_system.task_sequence import PickPlaceSequence, SequenceConfig, minimum_jerk


class PickPlaceSequenceTests(unittest.TestCase):
    def setUp(self):
        self.config = SequenceConfig(
            approach_frames=10,
            descend_frames=10,
            settle_open_frames=10,
            close_frames=10,
            lift_frames=10,
            transport_frames=10,
            lower_frames=10,
            place_hold_frames=10,
            release_frames=10,
            retreat_frames=10,
            final_settle_frames=10,
            gripper_open=0.035,
            gripper_closed=-0.008,
            gripper_place_release=0.018,
        )
        self.sequence = PickPlaceSequence(self.config)
        self.poses = ([0.0], [1.0], [2.0], [3.0], [4.0], [5.0])

    def output(self, frame):
        return self.sequence.output(frame, *self.poses)

    def test_phase_order(self):
        expected = [
            "approach_above_cube", "descend_to_cube", "settle_open", "close_gripper",
            "lift", "transport", "lower_to_place", "place_hold", "release_open",
            "retreat", "final_settle",
        ]
        self.assertEqual([self.output(i * 10).phase for i in range(11)], expected)

    def test_total_and_boundaries(self):
        self.assertEqual(self.config.total_frames, 110)
        self.assertEqual(self.sequence.boundary_frames(), {0, 9, 19, 29, 39, 49, 59, 69, 79, 89, 99})

    def test_gripper_endpoints(self):
        self.assertAlmostEqual(self.output(30).gripper_target_m, 0.035)
        self.assertAlmostEqual(self.output(39).gripper_target_m, -0.008)
        self.assertAlmostEqual(self.output(89).gripper_target_m, 0.018)
        self.assertAlmostEqual(self.output(110).gripper_target_m, 0.035)

    def test_minimum_jerk_timing_and_durations(self):
        self.assertAlmostEqual(minimum_jerk(0.0), 0.0)
        self.assertAlmostEqual(minimum_jerk(0.5), 0.5)
        self.assertAlmostEqual(minimum_jerk(1.0), 1.0)
        self.assertAlmostEqual(self.config.phase_durations_s[0], 10.0 / 60.0)


if __name__ == "__main__":
    unittest.main()
