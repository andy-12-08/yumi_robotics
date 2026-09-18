"""Reusable physical pick/place verification and retry decisions."""

from typing import TYPE_CHECKING, Any, Sequence

from pydantic import BaseModel, ConfigDict, Field

if TYPE_CHECKING:
    from pick_place.isaac.grasp import GraspMonitor


class VerificationPolicy(BaseModel):
    """Immutable thresholds for physical task verification."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    close_check_frame: int = Field(ge=0)
    lift_check_frame: int = Field(ge=0)
    maximum_pad_distance_m: float = Field(gt=0.0)
    maximum_finger_imbalance_m: float = Field(gt=0.0)
    minimum_lifted_cube_z_m: float
    placement_tolerance_m: float = Field(gt=0.0)
    near_target_recovery_radius_m: float = Field(gt=0.0)


class TaskVerifier:
    """Classify execution state using cube and gripper geometry."""

    def __init__(self, policy: VerificationPolicy, grasp_monitor: "GraspMonitor") -> None:
        """Initialize the verifier.

        Args:
            policy: Validated verification thresholds.
            grasp_monitor: Physical gripper geometry monitor.
        """
        self.policy = policy
        self.grasp_monitor = grasp_monitor

    def _grasp_failure(self, distance: float | None, imbalance: float | None, lost: bool = False):
        """Return a centered-grasp failure reason when thresholds are exceeded."""
        if distance is None or distance > self.policy.maximum_pad_distance_m:
            return "lost_centered_grip_during_lift" if lost else "no_centered_grip_after_close"
        if imbalance is not None and imbalance > self.policy.maximum_finger_imbalance_m:
            return "side_contact_not_centered_grip"
        return None

    @staticmethod
    def _dropped(cube_z_m: float, distance_m: float | None, maximum_z_m: float) -> bool:
        """Return whether cube height and gripper separation indicate a drop."""
        return cube_z_m < maximum_z_m and (distance_m is None or distance_m > 0.035)

    def _final_failure(self, cube_z_m, error_m, distance_m):
        """Classify a terminal placement observation.

        Args:
            cube_z_m: Observed cube-center height in metres.
            error_m: Planar distance from cube to placement target, if known.
            distance_m: Distance from cube to gripper pads, if known.

        Returns:
            Stable failure reason code, or ``None`` when placement and retreat
            satisfy all acceptance thresholds.
        """
        if cube_z_m >= 0.055 or error_m is None or error_m >= self.policy.placement_tolerance_m:
            if error_m is not None and error_m <= self.policy.near_target_recovery_radius_m and cube_z_m < 0.055:
                return "near_target_but_outside_precision_tolerance"
            return "final_place_verification_failed"
        if distance_m is not None and distance_m <= 0.060:
            return "gripper_not_clear_after_release"
        return None

    def should_retry(
        self,
        stage: Any,
        phase: str,
        attempt_frame: int,
        place_xy_m: Sequence[float],
    ) -> tuple[bool, str | None]:
        """Return whether the current execution state requires recovery.

        Args:
            stage: Active USD stage.
            phase: Current task phase.
            attempt_frame: Current frame within the attempt.
            place_xy_m: Placement target XY in metres.

        Returns:
            Retry flag and optional reason code.
        """
        cube = self.grasp_monitor.world_translation(stage, self.grasp_monitor.geometry.cube_prim_path)
        metrics = self.grasp_monitor.metrics(stage)
        distance = metrics.get("cube_to_pad_m")
        imbalance = metrics.get("finger_imbalance_m")
        if cube is None:
            return True, "missing_cube"
        error = self.grasp_monitor.placement_error_m(stage, place_xy_m)
        if phase == "close_gripper" and attempt_frame > self.policy.close_check_frame:
            reason = self._grasp_failure(distance, imbalance)
            return (reason is not None), reason
        if phase == "lift" and attempt_frame > self.policy.lift_check_frame:
            if cube[2] < self.policy.minimum_lifted_cube_z_m:
                return True, "cube_not_lifted"
            reason = self._grasp_failure(distance, imbalance, lost=True)
            return (reason is not None), reason
        if phase == "transport" and attempt_frame > 260 and self._dropped(cube[2], distance, 0.060):
            return True, "cube_dropped_before_place"
        if phase in ("lower_to_place", "place_hold") and (error is None or error > 0.050) and self._dropped(cube[2], distance, 0.045):
            return True, "cube_dropped_before_place"
        if phase == "final_settle":
            reason = self._final_failure(cube[2], error, distance)
            return (reason is not None), reason
        return False, None
