"""Construct validated runtime policies from application configuration."""

from pydantic import BaseModel, ConfigDict, Field

from pick_place.configuration import (
    CollisionConfig,
    DynamicsConfig,
    PlanningConfig,
    SafetyConfig,
    VerificationConfig,
)
from pick_place.core.dynamics import DynamicLimitPolicy
from pick_place.core.link_collision import LinkCollisionPolicy
from pick_place.core.perception import ObservationPolicy
from pick_place.core.planning import CollisionPreflightPolicy
from pick_place.core.safety import SafetyPolicy
from pick_place.core.supervisor import SupervisorPolicy
from pick_place.verification import VerificationPolicy


class VerificationTiming(BaseModel):
    """Provide attempt-frame offsets needed by verification policy."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    approach_frames: int = Field(gt=0)
    descend_frames: int = Field(gt=0)
    settle_open_frames: int = Field(gt=0)
    close_frames: int = Field(gt=0)
    lift_frames: int = Field(gt=0)


def build_observation_policy(
    workspace_x_m: tuple[float, float],
    workspace_y_m: tuple[float, float],
) -> ObservationPolicy:
    """Build calibrated-object acceptance bounds for perception.

    Args:
        workspace_x_m: Inclusive accepted world-frame X range in metres.
        workspace_y_m: Inclusive accepted world-frame Y range in metres.

    Returns:
        Observation policy enforcing frame, age, confidence, and workspace.
    """
    return ObservationPolicy(
        expected_frame_id="yumi_base",
        maximum_age_s=0.5,
        minimum_confidence=0.9,
        workspace_x_m=workspace_x_m,
        workspace_y_m=workspace_y_m,
        workspace_z_m=(0.0, 0.20),
    )


def build_supervisor_policy(config: PlanningConfig) -> SupervisorPolicy:
    """Build execution-frame and retry limits from planning configuration.

    Args:
        config: Validated task-planning limits.

    Returns:
        Supervisor policy governing attempt count and execution duration.
    """
    return SupervisorPolicy(
        maximum_execution_frames=config.maximum_execution_frames,
        maximum_attempts=config.maximum_attempts,
    )


def build_safety_policy(
    config: SafetyConfig,
    joint_limits_deg: tuple[tuple[float, float], ...],
) -> SafetyPolicy:
    """Build command-level joint, gripper, and step safety bounds.

    Args:
        config: Validated shared command-safety settings.
        joint_limits_deg: Per-joint inclusive angular limits in degrees.

    Returns:
        Safety policy consumed by the stateful command guard.
    """
    return SafetyPolicy(
        joint_limits_deg=joint_limits_deg,
        gripper_limits_m=config.gripper_limits_m,
        max_joint_step_deg=config.maximum_joint_step_deg,
        max_gripper_step_m=config.maximum_gripper_step_m,
    )


def build_collision_preflight_policy(
    config: CollisionConfig,
) -> CollisionPreflightPolicy:
    """Build virtual-TCP trajectory sampling and height-safety policy.

    Args:
        config: Validated collision clearance and sampling settings.

    Returns:
        TCP preflight policy without artificial planar workspace limits.
    """
    return CollisionPreflightPolicy(
        workspace_x_m=None,
        workspace_y_m=None,
        minimum_tcp_z_m=config.minimum_tcp_z_m,
        maximum_tcp_z_m=None,
        samples_per_segment=config.samples_per_segment,
    )


def build_dynamic_limit_policy(
    config: DynamicsConfig,
    control_period_s: float,
) -> DynamicLimitPolicy:
    """Build sampled joint velocity, acceleration, and jerk limits.

    Args:
        config: Validated per-joint dynamic constraints.
        control_period_s: Time interval between trajectory samples in seconds.

    Returns:
        Dynamic-limit policy used during trajectory preflight.
    """
    return DynamicLimitPolicy(
        maximum_velocity_deg_s=config.maximum_velocity_deg_s,
        maximum_acceleration_deg_s2=config.maximum_acceleration_deg_s2,
        maximum_jerk_deg_s3=config.maximum_jerk_deg_s3,
        control_period_s=control_period_s,
    )


def build_link_collision_policy(
    config: CollisionConfig,
    collision_frames: tuple[str, ...],
    active_suffix: str,
) -> LinkCollisionPolicy:
    """Build full-link clearance and allowed-contact rules.

    Args:
        config: Validated link-clearance settings.
        collision_frames: Ordered active-arm collision-frame names.
        active_suffix: YuMi arm suffix used to identify shoulder links.

    Returns:
        Link-collision policy with adjacent-link and body exclusions.
    """
    return LinkCollisionPolicy(
        minimum_clearance_m=config.minimum_link_clearance_m,
        table_z_m=0.0,
        excluded_obstacle_pairs=(
            (f"yumi_link_1_{active_suffix}", "robot_body:"),
            (
                f"yumi_link_1_{active_suffix}_to_yumi_link_2_{active_suffix}",
                "robot_body:",
            ),
        ),
        excluded_self_pairs=tuple(
            (collision_frames[first], collision_frames[second])
            for first in range(len(collision_frames))
            for second in range(first + 1, min(len(collision_frames), first + 3))
        ),
    )


def build_verification_policy(
    config: VerificationConfig,
    timing: VerificationTiming,
    placement_tolerance_m: float | None = None,
) -> VerificationPolicy:
    """Build physical grasp and placement verification checkpoints.

    Args:
        config: Validated grasp, lift, placement, and retry thresholds.
        timing: Current phase lengths used to derive absolute check frames.
        placement_tolerance_m: Optional target-profile tolerance override.

    Returns:
        Verification policy synchronized with the active task sequence.
    """
    close_check_frame = (
        timing.approach_frames
        + timing.descend_frames
        + timing.settle_open_frames
        + int(timing.close_frames * config.close_check_fraction)
    )
    lift_check_frame = (
        timing.approach_frames
        + timing.descend_frames
        + timing.settle_open_frames
        + timing.close_frames
        + int(timing.lift_frames * config.lift_check_fraction)
    )
    return VerificationPolicy(
        close_check_frame=close_check_frame,
        lift_check_frame=lift_check_frame,
        maximum_pad_distance_m=config.maximum_pad_distance_m,
        maximum_finger_imbalance_m=config.maximum_finger_imbalance_m,
        minimum_lifted_cube_z_m=config.minimum_lifted_cube_z_m,
        placement_tolerance_m=(
            config.placement_tolerance_m
            if placement_tolerance_m is None
            else float(placement_tolerance_m)
        ),
        near_target_recovery_radius_m=config.near_target_recovery_radius_m,
    )
