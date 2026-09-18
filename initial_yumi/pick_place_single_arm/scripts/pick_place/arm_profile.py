"""Declarative differences between the left and right production arms."""

from typing import Literal

from pydantic import Field

from .configuration import FrozenConfigModel, load_production_config


class ArmProfile(FrozenConfigModel):
    """Validated, immutable runtime profile for one YuMi arm."""

    name: Literal["left", "right"]
    backend_module: str = Field(min_length=1)
    joint_names: tuple[str, str, str, str, str, str, str]
    ready_pose_deg: tuple[float, float, float, float, float, float, float]
    initial_cube_xy_m: tuple[float, float]
    observation_pose_deg: tuple[float, float, float, float, float, float, float]
    validated_anchor_pick_xy_m: tuple[float, float]
    approach_frames: int = Field(gt=0)
    descend_frames: int = Field(gt=0)
    minimum_vertical_clearance_m: float = Field(gt=0.0)
    tcp_place_xy_correction_m: tuple[float, float]
    validated_place_above_seed_deg: tuple[float, float, float, float, float, float, float]
    validated_place_seed_deg: tuple[float, float, float, float, float, float, float]
    pick_gripper_base_rotation: tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
    ]
    camera_upper_field_y_m: float


def get_arm_profile(name: str) -> ArmProfile:
    """Build the validated runtime profile for one YuMi arm.

    Args:
        name: Arm identifier, either ``"left"`` or ``"right"``.

    Returns:
        Immutable profile containing arm-specific joints, poses, and timing.

    Raises:
        ValueError: If ``name`` does not identify a supported arm.
    """
    name = str(name).lower()
    if name not in ("left", "right"):
        raise ValueError("arm must be 'left' or 'right'")
    config = load_production_config()
    arm = getattr(config.arms, name)
    suffix = "l" if name == "left" else "r"
    joint_order = ("1", "2", "7", "3", "4", "5", "6")
    return ArmProfile(
        name=name,
        backend_module="pick_place.isaac.controller",
        joint_names=tuple(f"/yumi/joints/yumi_joint_{joint}_{suffix}" for joint in joint_order),
        ready_pose_deg=arm.fixed_park_deg,
        initial_cube_xy_m=arm.initial_cube_xy_m,
        # Workspace qualification used the baked fixed pose directly; it did
        # not move either active arm to a separate camera-clear pose. Starting
        # every production plan from the same pose preserves the measured
        # collision and reachability assumptions.
        observation_pose_deg=arm.fixed_park_deg,
        validated_anchor_pick_xy_m=arm.validated_anchor_pick_xy_m,
        approach_frames=arm.approach_frames,
        descend_frames=arm.descend_frames,
        minimum_vertical_clearance_m=arm.minimum_vertical_clearance_m,
        tcp_place_xy_correction_m=arm.tcp_place_xy_correction_m,
        validated_place_above_seed_deg=arm.validated_place_above_seed_deg,
        validated_place_seed_deg=arm.validated_place_seed_deg,
        pick_gripper_base_rotation=arm.pick_gripper_base_rotation,
        camera_upper_field_y_m=arm.camera_upper_field_y_m,
    )
