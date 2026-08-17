import unittest

from ideal_robotic_system.dynamics import DynamicLimitPolicy, validate_joint_dynamics


class DynamicLimitTests(unittest.TestCase):
    def setUp(self):
        self.policy = DynamicLimitPolicy(
            maximum_velocity_deg_s=(10,) * 7,
            maximum_acceleration_deg_s2=(100,) * 7,
            maximum_jerk_deg_s3=(1000,) * 7,
            control_period_s=0.1,
        )

    def test_accepts_bounded_trajectory(self):
        trajectory = [tuple(float(i) for _ in range(7)) for i in (0, 0.5, 1.0)]
        self.assertTrue(validate_joint_dynamics(trajectory, self.policy).allowed)

    def test_rejects_velocity_violation(self):
        trajectory = [(0.0,) * 7, (2.0,) + (0.0,) * 6]
        report = validate_joint_dynamics(trajectory, self.policy)
        self.assertEqual(report.reason, "joint_velocity_limit_violation")
        self.assertEqual(report.joint_index, 0)


if __name__ == "__main__":
    unittest.main()
