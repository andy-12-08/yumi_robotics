import unittest

from pydantic import ValidationError

from ideal_robotic_system.control import (
    GripperPositionCommand,
    JointPositionCommand,
    RobotCommand,
)


class RobotCommandModelTests(unittest.TestCase):
    def test_builds_complete_command(self):
        command = RobotCommand(
            arm=JointPositionCommand(positions_deg=(0, 1, 2, 3, 4, 5, 6)),
            gripper=GripperPositionCommand(opening_m=0.03),
        )
        self.assertEqual(len(command.arm.positions_deg), 7)
        self.assertAlmostEqual(command.gripper.opening_m, 0.03)

    def test_rejects_wrong_joint_count(self):
        with self.assertRaises(ValidationError):
            JointPositionCommand(positions_deg=(0, 1, 2))

    def test_rejects_invalid_drive_parameters(self):
        with self.assertRaises(ValidationError):
            JointPositionCommand(positions_deg=(0, 1, 2, 3, 4, 5, 6), stiffness=0)


if __name__ == "__main__":
    unittest.main()
