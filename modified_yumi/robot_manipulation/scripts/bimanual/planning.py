"""Object-frame planning for rigid, synchronized dual-arm motion."""

from math import cos, radians, sin

from .configuration import BimanualTaskConfig
from .models import ArmTarget, BimanualWaypoint


# The inactive right-arm target is retained only for the shared waypoint model;
# the solver holds that arm at its configured park pose.
RIGHT_GRASP_ROTATION = (
    (0.0, 1.0, 0.0),
    (1.0, 0.0, 0.0),
    (0.0, 0.0, -1.0),
)
LIFT_SEGMENTS = 5
CARRY_TILT_DEG = 0.0


def _add(
    first: tuple[float, float, float],
    second: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Add two three-dimensional vectors component-wise.

    Args:
        first: First Cartesian vector.
        second: Second Cartesian vector.

    Returns:
        Component-wise vector sum.
    """
    return tuple(a + b for a, b in zip(first, second))


def _tilt_about_local_y(rotation, angle_deg: float):
    """Post-multiply a TCP rotation by a local-Y tilt.

    Args:
        rotation: Three-by-three TCP rotation matrix.
        angle_deg: Local-Y tilt angle in degrees.

    Returns:
        Tilted three-by-three rotation matrix.
    """
    angle = radians(angle_deg)
    local = (
        (cos(angle), 0.0, sin(angle)),
        (0.0, 1.0, 0.0),
        (-sin(angle), 0.0, cos(angle)),
    )
    return tuple(
        tuple(
            sum(rotation[row][index] * local[index][column] for index in range(3))
            for column in range(3)
        )
        for row in range(3)
    )


class BimanualTaskPlanner:
    """Build paired TCP targets from one shared rigid-object trajectory."""

    def __init__(self, config: BimanualTaskConfig) -> None:
        """Store the validated task geometry and safety limits.

        Args:
            config: Validated task geometry, timing, and safety settings.

        Returns:
            None.
        """
        self.config = config

    def _waypoint(
        self,
        phase: str,
        center: tuple[float, float, float],
        left_seed: tuple[float, ...],
        right_seed: tuple[float, ...],
        opening: float,
        extra_height: float = 0.0,
        approach_clearance: float = 0.0,
        outward_clearance: float = 0.0,
        left_rotation=None,
    ) -> BimanualWaypoint:
        """Create a synchronized waypoint while preserving grasp spacing.

        Args:
            phase: Stable phase identifier.
            center: Desired object center in metres.
            left_seed: Preferred left-arm IK seed in degrees.
            right_seed: Preferred right-arm IK seed in degrees.
            opening: Gripper target opening in metres.
            extra_height: Additional vertical clearance in metres.
            approach_clearance: Left TCP displacement toward the robot (-X).
            outward_clearance: Symmetric TCP separation in metres.
            left_rotation: Optional left TCP rotation override.

        Returns:
            Paired Cartesian waypoint.
        """
        object_center = (center[0], center[1], center[2] + extra_height)
        return BimanualWaypoint(
            phase=phase,
            object_center_m=object_center,
            left=ArmTarget(
                position_m=_add(object_center, _add(
                    self.config.left_grasp_offset_m,
                    (-approach_clearance, outward_clearance, 0.0),
                )),
                rotation=(left_rotation or self.config.left_grasp_rotation),
                seed_pose_deg=left_seed,
            ),
            right=ArmTarget(
                position_m=_add(object_center, _add(
                    self.config.right_grasp_offset_m,
                    (0.0, -outward_clearance, 0.0),
                )),
                rotation=RIGHT_GRASP_ROTATION,
                seed_pose_deg=right_seed,
            ),
            gripper_opening_m=opening,
        )

    def cartesian_plan(self) -> tuple[BimanualWaypoint, ...]:
        """Return the complete synchronized grasp, transport, and park plan.

        Returns:
            Ordered paired-arm waypoints. Both grasp offsets remain fixed
            throughout transport so the object is never commanded to twist.
        """
        c = self.config
        left_seed, right_seed = c.left_park_pose_deg, c.right_park_pose_deg
        pregrasp = self._waypoint(
            "pregrasp", c.source_center_m, left_seed, right_seed,
            c.open_gripper_m, approach_clearance=c.pregrasp_clearance_m,
        )
        grasp = self._waypoint("grasp", c.source_center_m, left_seed, right_seed, c.open_gripper_m)
        close = self._waypoint("close", c.source_center_m, left_seed, right_seed, c.closed_gripper_m)
        settle = self._waypoint("settle", c.source_center_m, left_seed, right_seed, c.closed_gripper_m)
        # Anchor the vertical motion with intermediate Cartesian IK poses.
        # A single joint-space interpolation over the full lift bows the TCP
        # path enough to peel a fingertip off this very shallow housing rim.
        extraction_centers = (
            (c.source_center_m[0] - 0.010, c.source_center_m[1], c.source_center_m[2]),
            (c.source_center_m[0] - 0.020, c.source_center_m[1], c.source_center_m[2]),
        )
        raised_centers = tuple(
            (
                c.source_center_m[0] - 0.020,
                c.source_center_m[1],
                c.source_center_m[2] + c.lift_clearance_m * index / 3.0,
            )
            for index in range(1, 4)
        )
        lift_waypoints = tuple(
            self._waypoint(
                "lift" if index == LIFT_SEGMENTS else f"lift_{index}",
                center,
                left_seed,
                right_seed,
                c.closed_gripper_m,
                left_rotation=c.left_grasp_rotation,
            )
            for index, center in enumerate(
                (*extraction_centers, *raised_centers), start=1
            )
        )
        lift = lift_waypoints[-1]
        destination = (c.destination_center_m[0], c.destination_center_m[1], c.bin_release_height_m)
        lifted_source = lift.object_center_m
        lifted_destination = (destination[0], destination[1], destination[2] + c.lift_clearance_m)
        transit_1 = tuple(a + (b - a) / 3.0 for a, b in zip(lifted_source, lifted_destination))
        transit_2 = tuple(a + 2.0 * (b - a) / 3.0 for a, b in zip(lifted_source, lifted_destination))
        carry_rotation = _tilt_about_local_y(c.left_grasp_rotation, CARRY_TILT_DEG)
        transfer_1 = self._waypoint("transfer_1", transit_1, left_seed, right_seed, c.closed_gripper_m, left_rotation=carry_rotation)
        transfer_2 = self._waypoint("transfer_2", transit_2, left_seed, right_seed, c.closed_gripper_m, left_rotation=carry_rotation)
        transport = self._waypoint("transport", destination, left_seed, right_seed, c.closed_gripper_m, c.lift_clearance_m, left_rotation=carry_rotation)
        lower = self._waypoint("lower", destination, left_seed, right_seed, c.closed_gripper_m)
        release = self._waypoint("release", destination, left_seed, right_seed, c.open_gripper_m)
        retreat = self._waypoint(
            "retreat", destination, left_seed, right_seed,
            c.open_gripper_m, approach_clearance=c.pregrasp_clearance_m,
        )
        return (
            pregrasp, grasp, close, settle,
            *lift_waypoints,
            transfer_1, transfer_2, transport, lower, release, retreat,
        )
