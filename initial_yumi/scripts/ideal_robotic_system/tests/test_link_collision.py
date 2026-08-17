import unittest

from ideal_robotic_system.link_collision import (
    LinkCollisionPolicy, LinkGeometrySample, LinkSphere, validate_link_trajectory,
)
from ideal_robotic_system.planning import SphericalObstacle


class LinkCollisionTests(unittest.TestCase):
    def sample(self, links):
        return LinkGeometrySample(segment="motion", fraction=0.5, links=tuple(links))

    def test_accepts_clear_full_link_sample(self):
        links = [LinkSphere(link_name="l1", center_m=(0, 0, 0.2), radius_m=0.03),
                 LinkSphere(link_name="l2", center_m=(0.2, 0, 0.2), radius_m=0.03)]
        self.assertTrue(validate_link_trajectory([self.sample(links)], LinkCollisionPolicy()).allowed)

    def test_rejects_table_obstacle_and_self_collision(self):
        table = [LinkSphere(link_name="tool", center_m=(0, 0, 0.02), radius_m=0.02)]
        self.assertEqual(validate_link_trajectory([self.sample(table)], LinkCollisionPolicy()).reason,
                         "link_table_clearance_violation")
        obstacle_policy = LinkCollisionPolicy(
            obstacles=(SphericalObstacle(name="fixture", center_m=(0, 0, 0.2), radius_m=0.04),)
        )
        link = [LinkSphere(link_name="wrist", center_m=(0.07, 0, 0.2), radius_m=0.04)]
        self.assertEqual(validate_link_trajectory([self.sample(link)], obstacle_policy).reason,
                         "link_obstacle_clearance_violation")
        self_collision = [LinkSphere(link_name="l1", center_m=(0, 0, 0.2), radius_m=0.05),
                          LinkSphere(link_name="l4", center_m=(0.08, 0, 0.2), radius_m=0.05)]
        self.assertEqual(validate_link_trajectory([self.sample(self_collision)], LinkCollisionPolicy()).reason,
                         "robot_self_collision")

    def test_excludes_adjacent_link_pairs(self):
        links = [LinkSphere(link_name="l1", center_m=(0, 0, 0.2), radius_m=0.05),
                 LinkSphere(link_name="l2", center_m=(0.08, 0, 0.2), radius_m=0.05)]
        policy = LinkCollisionPolicy(excluded_self_pairs=(("l1", "l2"),))
        self.assertTrue(validate_link_trajectory([self.sample(links)], policy).allowed)


if __name__ == "__main__":
    unittest.main()
