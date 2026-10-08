"""Adapters from validated Isaac services to reusable manipulation contracts."""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

from manipulation.models import (
    IkRequest,
    IkResult,
    MotionPlan,
    MotionPlanRequest,
    ObjectObservation,
    ObservationRequest,
    Pose3D,
)


class LulaIkPlannerAdapter:
    """Expose the existing degree-based Lula planner through SI-unit contracts."""

    def __init__(self, planner: Any) -> None:
        """Store the validated Lula planner being adapted.

        Args:
            planner: Existing planner exposing ``solve`` and asset helpers.
        """
        self.planner = planner

    def solve_pose(self, request: IkRequest) -> IkResult:
        """Solve a neutral IK request with the calibrated Lula implementation.

        Args:
            request: SI-unit pose target, seed, and tolerances.

        Returns:
            Neutral IK result containing the selected radian joint solution.
        """
        try:
            result = self.planner.solve(
                request.target_pose.position_m,
                request.target_pose.rotation,
                tuple(math.degrees(value) for value in request.seed_positions_rad),
                "contract_pose_target",
            )
        except Exception as exc:
            return IkResult(succeeded=False, reason=str(exc))
        return IkResult(
            succeeded=True,
            joint_positions_rad=tuple(
                math.radians(float(value)) for value in result["pose"]
            ),
            position_error_m=float(result["position_error_m"]),
            orientation_error_rad=float(result["orientation_error_rad"]),
        )

    def __getattr__(self, name: str) -> Any:
        """Delegate the validated legacy API during incremental migration.

        Args:
            name: Attribute requested by existing controller code.

        Returns:
            Corresponding attribute from the wrapped Lula planner.
        """
        return getattr(self.planner, name)


class CumotionPlannerAdapter:
    """Bind contextual Isaac services to the neutral motion-planner contract."""

    def __init__(
        self,
        planner: Any,
        stage: Any,
        control_period_s: float,
        collision_validator: Callable[[str, list[list[float]]], Any],
    ) -> None:
        """Capture runtime context required by the existing cuMotion planner.

        Args:
            planner: Validated degree-based cuMotion planner.
            stage: Active USD stage used to initialize motion generation.
            control_period_s: Sampling period for the returned trajectory.
            collision_validator: Full-link validation callback for sampled paths.
        """
        self.planner = planner
        self.stage = stage
        self.control_period_s = float(control_period_s)
        self.collision_validator = collision_validator

    def plan(self, request: MotionPlanRequest) -> MotionPlan:
        """Plan a neutral request with cuMotion and return an SI-unit trajectory.

        Args:
            request: Start, goal, arm, and diagnostic segment name.

        Returns:
            Collision-validated joint trajectory in radians.
        """
        samples_deg = self.planner.plan_segment(
            self.stage,
            request.segment_name,
            tuple(math.degrees(value) for value in request.start_positions_rad),
            tuple(math.degrees(value) for value in request.goal_positions_rad),
            self.control_period_s,
            self.collision_validator,
        )
        duration_s = max(0.0, (len(samples_deg) - 1) * self.control_period_s)
        return MotionPlan(
            arm_id=request.arm_id,
            segment_name=request.segment_name,
            waypoints_rad=tuple(
                tuple(math.radians(float(value)) for value in row)
                for row in samples_deg
            ),
            duration_s=duration_s,
            planner="nvidia_cumotion",
        )


class RgbdPerceptionProviderAdapter:
    """Expose calibrated RGB-D perception through a neutral observation API."""

    def __init__(self, perception: Any) -> None:
        """Store the calibrated perception pipeline being adapted.

        Args:
            perception: Existing pipeline returning calibrated cube observations.
        """
        self.perception = perception

    def observe(
        self,
        request: ObservationRequest | str,
        prim_path: str | None = None,
    ) -> ObjectObservation | Any:
        """Observe an object through either neutral or legacy call syntax.

        Args:
            request: Neutral request or legacy object identifier.
            prim_path: Optional legacy USD prim path.

        Returns:
            Neutral observation for a request model, otherwise the unchanged
            calibrated observation expected by the validated controller.
        """
        if isinstance(request, str):
            return self.perception.observe(request, prim_path)
        observation = self.perception.observe(request.object_id, prim_path)
        return ObjectObservation(
            object_id=observation.object_id,
            pose=Pose3D(
                frame=observation.frame_id,
                position_m=tuple(observation.position_m),
                rotation=_quaternion_xyzw_to_matrix(observation.orientation_xyzw),
            ),
            timestamp_s=observation.timestamp_s,
            confidence=observation.confidence,
            source=observation.source,
        )

    def __getattr__(self, name: str) -> Any:
        """Delegate pipeline details needed by recovery and retargeting code.

        Args:
            name: Attribute requested by existing perception code.

        Returns:
            Corresponding attribute from the calibrated pipeline.
        """
        return getattr(self.perception, name)


def _quaternion_xyzw_to_matrix(quaternion: tuple[float, float, float, float]):
    """Convert an XYZW quaternion into a three-by-three rotation matrix.

    Args:
        quaternion: Quaternion ordered as X, Y, Z, W.

    Returns:
        Immutable row-major rotation matrix.
    """
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        raise ValueError("observation quaternion must have nonzero magnitude")
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )
