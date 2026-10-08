"""Trajectory safety and timing validation for pick-place execution."""

from typing import Any

from pydantic import BaseModel, ConfigDict

from pick_place.policies import VerificationTiming, build_verification_policy
from pick_place.isaac import collision as collision_checks


class AttemptJointPlan(BaseModel):
    """Collect the six joint poses defining one pick-place attempt."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    recovery_pose: tuple[float, ...]
    approach_pose: tuple[float, ...]
    pick_pose: tuple[float, ...]
    lift_pose: tuple[float, ...]
    place_above_pose: tuple[float, ...]
    place_pose: tuple[float, ...]

    def ordered_poses(self) -> tuple[tuple[float, ...], ...]:
        """Return poses in the deterministic task-sequence order.

        Returns:
            Recovery, approach, pick, lift, place-above, and place poses.
        """
        return (
            self.recovery_pose,
            self.approach_pose,
            self.pick_pose,
            self.lift_pose,
            self.place_above_pose,
            self.place_pose,
        )


class TrajectoryPreflightService:
    """Validate TCP, robot-link, and dynamic trajectory constraints."""

    def __init__(
        self,
        services: Any,
        verification_config: Any,
        target_tolerance_m: float,
    ) -> None:
        """Bind configured planners, policies, sequence, and verifier.

        Args:
            services: Controller service bundle containing validation policies.
            verification_config: Task-verification threshold configuration.
            target_tolerance_m: Accepted final placement error in metres.
        """
        self.services = services
        self.verification_config = verification_config
        self.target_tolerance_m = float(target_tolerance_m)

    def validate_tcp(self, poses: Any) -> Any:
        """Validate TCP clearance across named joint-space segments.

        Args:
            poses: Named start/end joint-pose segments in degrees.

        Returns:
            TCP collision-preflight report.
        """
        return collision_checks.validate_tcp_joint_plan(
            poses,
            self.services.ik_planner.solver(),
            self.services.plan_composer.config.tcp_frame,
            self.services.collision_preflight_policy,
        )

    def validate_dynamics(self, plan: AttemptJointPlan) -> Any:
        """Validate velocity, acceleration, and jerk for one attempt.

        Args:
            plan: Ordered task joint poses.

        Returns:
            Dynamic-limit report with observed extrema and first violation.
        """
        return collision_checks.validate_sequence_dynamics(
            self.services.task_sequence,
            plan.ordered_poses(),
            self.services.dynamic_limit_policy,
        )

    def validate_link_samples(
        self,
        segment_name: str,
        joint_poses: Any,
        stage: Any,
    ) -> Any:
        """Validate robot-link geometry for one sampled segment.

        Args:
            segment_name: Diagnostic trajectory-segment name.
            joint_poses: Ordered joint samples in degrees.
            stage: Active USD stage containing obstacles.

        Returns:
            Link-collision report for the sampled segment.
        """
        return collision_checks.validate_link_samples(
            segment_name,
            joint_poses,
            stage,
            self.services.link_collision_context,
        )

    def validate_links(self, poses: Any, stage: Any) -> Any:
        """Validate link geometry across a complete named joint plan.

        Args:
            poses: Named joint-space path segments in degrees.
            stage: Active USD stage containing obstacles.

        Returns:
            Aggregate link report ending at the first unsafe segment.
        """
        return collision_checks.validate_link_joint_plan(
            poses,
            lambda name, samples: self.validate_link_samples(name, samples, stage),
        )

    def refresh_verifier_timing(self) -> None:
        """Synchronize verification checkpoints with stretched phase timing.

        Side Effects:
            Replaces the verifier policy using current task-sequence lengths.
        """
        config = self.services.task_sequence.config
        self.services.task_verifier.policy = build_verification_policy(
            self.verification_config,
            VerificationTiming(
                approach_frames=config.approach_frames,
                descend_frames=config.descend_frames,
                settle_open_frames=config.settle_open_frames,
                close_frames=config.close_frames,
                lift_frames=config.lift_frames,
            ),
            self.target_tolerance_m,
        )
