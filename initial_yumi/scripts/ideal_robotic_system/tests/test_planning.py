import unittest

from ideal_robotic_system.planning import (
    CollisionPreflightPolicy,
    SphericalObstacle,
    TcpTrajectorySample,
    validate_tcp_trajectory,
)


class CollisionPreflightTests(unittest.TestCase):
    def setUp(self):
        self.policy = CollisionPreflightPolicy(
            workspace_x_m=(0.25, 0.45), workspace_y_m=(-0.3, 0.05),
            minimum_tcp_z_m=0.012, maximum_tcp_z_m=0.4, samples_per_segment=20,
        )

    def sample(self, position):
        return TcpTrajectorySample(segment="test", fraction=0.5, position_m=position)

    def test_accepts_clear_trajectory(self):
        report = validate_tcp_trajectory([self.sample((0.33, -0.18, 0.02))], self.policy)
        self.assertTrue(report.allowed)

    def test_rejects_table_and_workspace_violations(self):
        table = validate_tcp_trajectory([self.sample((0.33, -0.18, 0.005))], self.policy)
        self.assertEqual(table.reason, "tcp_table_clearance_violation")
        workspace = validate_tcp_trajectory([self.sample((0.5, -0.18, 0.1))], self.policy)
        self.assertEqual(workspace.reason, "tcp_outside_x_workspace")

    def test_rejects_inflated_tool_collision_with_named_obstacle(self):
        policy = self.policy.model_copy(
            update={
                "tcp_clearance_radius_m": 0.02,
                "spherical_obstacles": (
                    SphericalObstacle(name="fixture", center_m=(0.35, -0.10, 0.10), radius_m=0.03),
                ),
            }
        )
        sample = self.sample((0.39, -0.10, 0.10))
        report = validate_tcp_trajectory([sample], policy)
        self.assertFalse(report.allowed)
        self.assertEqual(report.reason, "tcp_obstacle_clearance_violation")
        self.assertEqual(report.colliding_obstacle, "fixture")


if __name__ == "__main__":
    unittest.main()
