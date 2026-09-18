"""Reusable Cartesian pick/place task-plan composition."""

from typing import Any, Sequence

from pydantic import BaseModel, ConfigDict, Field

from pick_place.isaac.ik import LulaIkPlanner


class TaskPlanningConfig(BaseModel):
    """Immutable task geometry and validated placement configuration."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    planner_mode: str = Field(min_length=1)
    tcp_frame: str = Field(min_length=1)
    minimum_vertical_clearance_m: float = Field(gt=0.0)
    contact_settle_offset_m: float
    grasp_xy_correction_m: tuple[float, float]
    place_xy_correction_m: tuple[float, float]
    place_above_seed_deg: tuple[float, ...]
    place_seed_deg: tuple[float, ...]
    place_rotation: tuple[tuple[float, float, float], ...]
    joint_limits_deg: tuple[tuple[float, float], ...]
    descent_step_m: float = Field(gt=0.0)
    orientations: tuple[tuple[str, tuple[tuple[float, float, float], ...], float, float], ...]


class TaskPlan(BaseModel):
    """Validated IK poses, targets, and diagnostics for one task attempt."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    approach_pose: list[float]
    pick_pose: list[float]
    lift_pose: list[float]
    place_above_pose: list[float]
    place_pose: list[float]
    descent_path: list[list[float]]
    pick_rotation: list[list[float]]
    orientation_label: str
    details: dict[str, Any]


class PickPlacePlanComposer:
    """Compose sequential multi-start IK for a pick/place task."""

    def __init__(self, config: TaskPlanningConfig, ik_planner: LulaIkPlanner) -> None:
        """Initialize the composer.

        Args:
            config: Validated task-planning configuration.
            ik_planner: Reusable 6D inverse-kinematics planner.
        """
        self.config = config
        self.ik_planner = ik_planner

    @staticmethod
    def _corrected_xy(xy_m: Sequence[float], correction_m: Sequence[float]) -> list[float]:
        """Apply an XY tool/object correction in metres."""
        return [float(xy_m[0]) + correction_m[0], float(xy_m[1]) + correction_m[1]]

    def _nearest_equivalent_pose(
        self, pose_deg: Sequence[float], reference_deg: Sequence[float]
    ) -> list[float]:
        """Map periodic joints to limit-valid equivalents near a reference.

        Args:
            pose_deg: Candidate joint pose in degrees.
            reference_deg: Reference pose used to choose full-turn variants.

        Returns:
            Equivalent pose minimizing angular displacement while respecting limits.
        """
        result = []
        for value, reference, limits in zip(
            pose_deg, reference_deg, self.config.joint_limits_deg
        ):
            candidates = [
                float(value) + 360.0 * turn
                for turn in range(-2, 3)
                if limits[0] <= float(value) + 360.0 * turn <= limits[1]
            ]
            result.append(
                min(candidates, key=lambda candidate: abs(candidate - reference))
                if candidates else float(value)
            )
        return result

    def _solve_descent(
        self,
        approach: dict[str, Any],
        approach_target: Sequence[float],
        pick_target: Sequence[float],
        lift_target: Sequence[float],
    ) -> tuple[dict[str, Any], dict[str, Any], list[dict[str, Any]], list[list[float]], str, float, float, list[dict[str, str]]]:
        """Solve a Cartesian descent ladder and select a safe grasp orientation.

        Args:
            approach: Accepted IK result at the approach pose.
            approach_target: TCP approach XYZ position in metres.
            pick_target: TCP grasp XYZ position in metres.
            lift_target: TCP lift XYZ position in metres.

        Returns:
            Pick and lift solutions, descent solutions/path, selected orientation
            metadata, and diagnostics for rejected orientation candidates.

        Raises:
            RuntimeError: If every configured orientation fails descent planning.
        """
        failures: list[dict[str, str]] = []
        for label, rotation_tuple, tilt_deg, azimuth_deg in self.config.orientations:
            rotation = [list(row) for row in rotation_tuple]
            try:
                solutions: list[dict[str, Any]] = []
                seed = list(approach["pose"])
                z_m = float(approach_target[2]) - self.config.descent_step_m
                index = 0
                while z_m > float(pick_target[2]) + 1e-6:
                    index += 1
                    target = [pick_target[0], pick_target[1], z_m]
                    try:
                        solved = self.ik_planner.solve_once(target, rotation, seed, f"{label}_descent_{index}")
                        solved["seed_source"] = "preceding_5mm_waypoint"
                    except Exception:
                        solved = self.ik_planner.solve(target, rotation, seed, f"{label}_descent_{index}_recovery")
                    seed = list(solved["pose"])
                    solutions.append(solved)
                    z_m -= self.config.descent_step_m
                pick = self.ik_planner.solve(pick_target, rotation, seed, f"pick_{label}")
                lift = self.ik_planner.solve(lift_target, rotation, pick["pose"], f"lift_{label}")
                solutions.append(pick)
                descent_path = [list(approach["pose"])] + [list(item["pose"]) for item in solutions]
                return pick, lift, solutions, descent_path, label, tilt_deg, azimuth_deg, failures
            except Exception as exc:
                failures.append({"orientation": label, "error": str(exc)})
        raise RuntimeError(f"adaptive upright/small-tilt grasp failed: {failures}")

    def compose(
        self,
        perceived_xyz_m: Sequence[float],
        place_xy_m: Sequence[float],
        recovery_pose_deg: Sequence[float],
        anchor_error_m: float,
    ) -> TaskPlan:
        """Compose the complete sequential IK plan.

        Args:
            perceived_xyz_m: Perceived cube centre XYZ in metres.
            place_xy_m: Placement target XY in metres.
            recovery_pose_deg: Current starting joint pose in degrees.
            anchor_error_m: Distance from the validated pickup anchor.

        Returns:
            Immutable task plan and planning diagnostics.
        """
        c = self.config
        pick_xy = self._corrected_xy(perceived_xyz_m, c.grasp_xy_correction_m)
        place_xy = self._corrected_xy(place_xy_m, c.place_xy_correction_m)
        z_m = float(perceived_xyz_m[2])
        pick_target = [pick_xy[0], pick_xy[1], z_m]
        approach_target = [pick_xy[0], pick_xy[1], z_m + c.minimum_vertical_clearance_m]
        lift_target = list(approach_target)
        place_z = z_m + c.contact_settle_offset_m
        place_above_target = [place_xy[0], place_xy[1], place_z + c.minimum_vertical_clearance_m]
        place_target = [place_xy[0], place_xy[1], place_z]
        approach = self.ik_planner.solve(approach_target, c.place_rotation, recovery_pose_deg, "approach")
        pick, lift, _, descent_path, label, tilt, azimuth, rejected = self._solve_descent(
            approach, approach_target, pick_target, lift_target
        )
        place_above = self.ik_planner.solve(place_above_target, c.place_rotation, c.place_above_seed_deg, "place_above_same_grasp_orientation")
        place = self.ik_planner.solve(place_target, c.place_rotation, c.place_seed_deg, "place_same_grasp_orientation")
        place_above_pose = self._nearest_equivalent_pose(
            c.place_above_seed_deg, lift["pose"]
        )
        place_pose = self._nearest_equivalent_pose(c.place_seed_deg, place_above_pose)
        details = {
            "configuration_source": "ready_to_dynamic_pickup_validated_placement_chain",
            "validated_anchor_error_m": anchor_error_m, "frame": c.tcp_frame,
            "pick_target": pick_target, "approach_target": approach_target,
            "lift_target": lift_target, "place_above_target": place_above_target,
            "place_target": place_target,
            "tcp_grasp_xy_correction_m": c.grasp_xy_correction_m,
            "tcp_place_xy_correction_m": c.place_xy_correction_m,
            "approach_error_m": approach["position_error_m"], "pick_error_m": pick["position_error_m"],
            "lift_error_m": lift["position_error_m"], "place_above_error_m": place_above["position_error_m"],
            "place_error_m": place["position_error_m"],
            "ik_seed_sources": {name: result.get("seed_source") for name, result in (("approach", approach), ("pick", pick), ("lift", lift), ("place_above", place_above), ("place", place))},
            "descent_strategy": "5_mm_seeded_cartesian_ik_then_smooth_constrained_execution",
            "descent_waypoint_count": len(descent_path),
            "pick_orientation_strategy": "upright_first_then_small_tilt_fallback",
            "selected_pick_orientation": label,
            "selected_pick_tilt_deg": tilt, "selected_pick_tilt_azimuth_deg": azimuth,
            "rejected_pick_orientations": rejected,
            "placement_orientation_source": "validated_arm_specific_placement_orientation",
        }
        for name, result in (("approach", approach), ("pick", pick), ("lift", lift), ("place_above", place_above), ("place", place)):
            details[f"{name}_orientation_error_rad"] = result["orientation_error_rad"]
            details[f"{name}_deviation_deg"] = result["stable_deviation_deg"]
        return TaskPlan(
            approach_pose=approach["pose"], pick_pose=pick["pose"], lift_pose=lift["pose"],
            place_above_pose=place_above_pose, place_pose=place_pose,
            descent_path=descent_path, pick_rotation=[list(row) for row in next(item[1] for item in c.orientations if item[0] == label)],
            orientation_label=label, details=details,
        )
