import math
import unittest

from ideal_robotic_system.safety import CommandSafetyGuard, SafetyPolicy


class CommandSafetyGuardTests(unittest.TestCase):
    def setUp(self):
        policy = SafetyPolicy(
            joint_limits_deg=((-10.0, 10.0), (-20.0, 20.0)),
            gripper_limits_m=(-0.01, 0.04),
            max_joint_step_deg=2.0,
            max_gripper_step_m=0.005,
        )
        self.guard = CommandSafetyGuard(policy)
        self.guard.reset((0.0, 0.0), 0.02)

    def test_accepts_and_commits_safe_command(self):
        self.assertTrue(self.guard.accept((1.0, -1.5), 0.018).allowed)
        self.assertTrue(self.guard.accept((2.0, -2.0), 0.016).allowed)

    def test_rejects_joint_limit_and_step(self):
        self.assertEqual(self.guard.check((11.0, 0.0), 0.02).reason, "joint_limit_violation")
        decision = self.guard.check((3.0, 0.0), 0.02)
        self.assertEqual(decision.reason, "joint_step_limit_violation")
        self.assertEqual(decision.joint_index, 0)

    def test_rejects_bad_gripper_and_non_finite(self):
        self.assertEqual(self.guard.check((0.0, 0.0), 0.05).reason, "gripper_limit_violation")
        self.assertEqual(self.guard.check((0.0, 0.0), 0.03).reason, "gripper_step_limit_violation")
        self.assertEqual(self.guard.check((math.nan, 0.0), 0.02).reason, "non_finite_joint_command")

    def test_rejected_command_does_not_change_baseline(self):
        self.assertFalse(self.guard.accept((3.0, 0.0), 0.02).allowed)
        self.assertTrue(self.guard.accept((1.0, 0.0), 0.02).allowed)


if __name__ == "__main__":
    unittest.main()
