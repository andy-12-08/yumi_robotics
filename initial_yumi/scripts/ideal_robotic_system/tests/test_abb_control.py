import unittest

from ideal_robotic_system.abb_control import (
    AbbCommissioningGate,
    AbbControllerState,
    AbbDryRunController,
    AbbTransportConfig,
)
from ideal_robotic_system.control import GripperPositionCommand, JointPositionCommand, RobotCommand


class AbbDryRunControllerTests(unittest.TestCase):
    def test_commissioning_gate_is_fail_closed(self):
        gate = AbbCommissioningGate()
        self.assertEqual(gate.check(AbbControllerState()).reason, "rws_not_authenticated")
        ready = AbbControllerState(
            authenticated=True, motors_on=True, automatic_mode=True,
            rapid_running=True, egm_configured=True, safety_chain_ok=True,
        )
        self.assertTrue(gate.check(ready).allowed)
        config = AbbTransportConfig(host="192.0.2.10", robotware_major=6)
        self.assertEqual(config.mechanism, "ROB_R")
    def command(self, opening=0.035):
        return RobotCommand(
            arm=JointPositionCommand(positions_deg=(1, 2, 3, 4, 5, 6, 7)),
            gripper=GripperPositionCommand(opening_m=opening),
        )

    def test_translates_and_records_without_transport(self):
        controller = AbbDryRunController()
        setpoint = controller.apply(self.command())
        self.assertEqual(setpoint.axes_deg, (1, 2, 3, 4, 5, 6, 7))
        self.assertAlmostEqual(setpoint.gripper_opening_mm, 35.0)
        self.assertEqual(len(controller.commands), 1)

    def test_clamps_signed_sim_gripper_and_refuses_connection(self):
        controller = AbbDryRunController()
        self.assertEqual(controller.translate(self.command(-0.008)).gripper_opening_mm, 0.0)
        with self.assertRaisesRegex(RuntimeError, "cannot connect"):
            controller.connect()


if __name__ == "__main__":
    unittest.main()
