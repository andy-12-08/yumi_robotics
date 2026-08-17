import unittest

from ideal_robotic_system.perception import ObjectObservation, ObservationPolicy, validate_observation
from ideal_robotic_system.planning import CollisionPreflightPolicy, SphericalObstacle, TcpTrajectorySample, validate_tcp_trajectory
from ideal_robotic_system.safety import CellSafetyInterlock, CellSafetyState, CommandSafetyGuard, SafetyPolicy
from ideal_robotic_system.supervisor import SupervisorPolicy, TaskSupervisor
from ideal_robotic_system.verification import LiftVerificationPolicy, verify_lift


class FaultInjectionTests(unittest.TestCase):
    def setUp(self):
        self.observation_policy = ObservationPolicy(
            expected_frame_id="base", maximum_age_s=0.5, minimum_confidence=0.9,
            workspace_x_m=(0.3, 0.4), workspace_y_m=(-0.2, 0.0), workspace_z_m=(0.0, 0.2),
        )

    def observation(self, timestamp=10.0, confidence=0.99):
        return ObjectObservation(
            object_id="cube", position_m=(0.33, -0.1, 0.02), orientation_xyzw=(0, 0, 0, 1),
            frame_id="base", timestamp_s=timestamp, confidence=confidence, source="fault_test",
        )

    def test_stale_and_low_confidence_perception_fail_closed(self):
        self.assertEqual(validate_observation(self.observation(9.0), self.observation_policy, 10.0).reason, "stale_observation")
        self.assertEqual(validate_observation(self.observation(confidence=0.2), self.observation_policy, 10.0).reason, "low_confidence")

    def test_dropped_object_is_detected(self):
        policy = LiftVerificationPolicy(minimum_object_z_m=0.05, maximum_tool_distance_m=0.03)
        self.assertEqual(verify_lift(0.015, 0.10, policy).reason, "object_not_lifted")
        self.assertEqual(verify_lift(0.08, 0.10, policy).reason, "object_dropped_or_grip_lost")

    def test_blocked_path_is_rejected(self):
        policy = CollisionPreflightPolicy(
            workspace_x_m=(0.2, 0.5), workspace_y_m=(-0.3, 0.1), minimum_tcp_z_m=0.01,
            maximum_tcp_z_m=0.4, samples_per_segment=2, tcp_clearance_radius_m=0.02,
            spherical_obstacles=(SphericalObstacle(name="block", center_m=(0.33, -0.1, 0.1), radius_m=0.03),),
        )
        sample = TcpTrajectorySample(segment="transport", fraction=0.5, position_m=(0.33, -0.1, 0.1))
        self.assertEqual(validate_tcp_trajectory([sample], policy).reason, "tcp_obstacle_clearance_violation")

    def test_unsafe_command_and_controller_timeout_fail_closed(self):
        guard = CommandSafetyGuard(SafetyPolicy(
            joint_limits_deg=((-10.0, 10.0),), gripper_limits_m=(0.0, 0.04),
            max_joint_step_deg=2.0, max_gripper_step_m=0.01,
        ))
        self.assertEqual(guard.check((20.0,), 0.02).reason, "joint_limit_violation")
        supervisor = TaskSupervisor(SupervisorPolicy(maximum_execution_frames=5, maximum_attempts=2))
        supervisor.ready(); supervisor.start()
        self.assertFalse(supervisor.check_runtime(frame=6, attempt=1))
        self.assertEqual(supervisor.faults[-1].code, "execution_timeout")

    def test_cell_safety_chain_fails_closed(self):
        interlock = CellSafetyInterlock()
        self.assertTrue(interlock.check(CellSafetyState()).allowed)
        self.assertEqual(
            interlock.check(CellSafetyState(emergency_stop_released=False)).reason,
            "emergency_stop_active",
        )
        self.assertEqual(interlock.check(CellSafetyState(guard_closed=False)).reason, "guard_open")
        self.assertEqual(
            interlock.check(CellSafetyState(protective_stop_clear=False)).reason,
            "protective_stop_active",
        )


if __name__ == "__main__":
    unittest.main()
