"""Typed YuMi kinematic paths and conservative collision geometry."""

from typing import Literal

from pydantic import BaseModel, ConfigDict


class BodyCollisionSphere(BaseModel):
    """Approximate one fixed robot-body region in the YuMi base frame."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    center_m: tuple[float, float, float]
    radius_m: float


class YumiArmGeometry(BaseModel):
    """Hold generated paths and validated geometry for one active YuMi arm."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    active_suffix: Literal["l", "r"]
    inactive_suffix: Literal["l", "r"]
    active_joint_paths: tuple[str, ...]
    active_urdf_joint_names: tuple[str, ...]
    inactive_joint_paths: tuple[str, ...]
    inactive_urdf_joint_names: tuple[str, ...]
    gripper_joint_paths: tuple[str, ...]
    finger_link_paths: tuple[str, ...]
    finger_collider_paths: tuple[str, ...]
    ik_frame: str
    joint_limits_deg: tuple[tuple[float, float], ...]
    active_collision_frames: tuple[str, ...]
    active_collision_radii_m: tuple[float, ...]
    parked_collision_paths: tuple[str, ...]
    parked_collision_radii_m: tuple[float, ...]
    body_collision_spheres: tuple[BodyCollisionSphere, ...]
    grasp_local_x_mid_m: float
    grasp_local_y_mid_m: float
    grasp_local_tip_z_m: float
    grasp_local_body_z_m: float


_JOINT_ORDER = ("1", "2", "7", "3", "4", "5", "6")
_JOINT_LIMITS_DEG = (
    (-168.5, 168.5),
    (-143.5, 43.5),
    (-168.5, 168.5),
    (-123.5, 80.0),
    (-290.0, 290.0),
    (-88.0, 138.0),
    (-229.0, 229.0),
)
_LINK_RADII_M = (0.055, 0.050, 0.045, 0.045, 0.040, 0.035, 0.032, 0.040)
_BODY_SPHERES = (
    ((-0.29, -0.10, 0.00), 0.125), ((-0.29, 0.10, 0.00), 0.125),
    ((-0.14, -0.10, 0.00), 0.125), ((-0.14, 0.10, 0.00), 0.125),
    ((0.01, -0.10, 0.00), 0.120), ((0.01, 0.10, 0.00), 0.120),
    ((-0.29, -0.10, 0.09), 0.125), ((-0.29, 0.10, 0.09), 0.125),
    ((-0.14, -0.10, 0.09), 0.125), ((-0.14, 0.10, 0.09), 0.125),
    ((0.01, -0.10, 0.09), 0.115), ((0.01, 0.10, 0.09), 0.115),
    ((-0.25, 0.00, 0.19), 0.135), ((-0.24, 0.00, 0.31), 0.140),
    ((-0.28, -0.07, 0.37), 0.105), ((-0.28, 0.07, 0.37), 0.105),
    ((-0.14, -0.07, 0.37), 0.105), ((-0.14, 0.07, 0.37), 0.105),
    ((0.00, -0.07, 0.37), 0.105), ((0.00, 0.07, 0.37), 0.105),
    ((-0.27, -0.06, 0.45), 0.095), ((-0.27, 0.06, 0.45), 0.095),
    ((-0.14, -0.06, 0.45), 0.095), ((-0.14, 0.06, 0.45), 0.095),
    ((-0.01, -0.06, 0.45), 0.095), ((-0.01, 0.06, 0.45), 0.095),
)


def build_yumi_arm_geometry(arm_name: Literal["left", "right"]) -> YumiArmGeometry:
    """Build immutable joint paths and collision geometry for one active arm.

    Args:
        arm_name: Arm selected to execute the pick-and-place task.

    Returns:
        Generated active/inactive paths and validated YuMi dimensions.
    """
    active = "l" if arm_name == "left" else "r"
    inactive = "r" if active == "l" else "l"
    active_frames = tuple(
        [f"yumi_link_{index}_{active}" for index in range(1, 8)]
        + [f"gripper_{active}_base"]
    )
    return YumiArmGeometry(
        active_suffix=active,
        inactive_suffix=inactive,
        active_joint_paths=tuple(
            f"/yumi/joints/yumi_joint_{joint}_{active}" for joint in _JOINT_ORDER
        ),
        active_urdf_joint_names=tuple(
            f"yumi_joint_{joint}_{active}" for joint in _JOINT_ORDER
        ),
        inactive_joint_paths=tuple(
            f"/yumi/joints/yumi_joint_{joint}_{inactive}" for joint in _JOINT_ORDER
        ),
        inactive_urdf_joint_names=tuple(
            f"yumi_joint_{joint}_{inactive}" for joint in _JOINT_ORDER
        ),
        gripper_joint_paths=(
            f"/yumi/joints/gripper_{active}_joint",
            f"/yumi/joints/gripper_{active}_joint_m",
        ),
        finger_link_paths=(
            f"/yumi/gripper_{active}_finger_l",
            f"/yumi/gripper_{active}_finger_r",
        ),
        finger_collider_paths=(
            f"/yumi/gripper_{active}_finger_l/collisions/finger/node_STL_BINARY_",
            f"/yumi/gripper_{active}_finger_r/collisions/finger/node_STL_BINARY_",
        ),
        ik_frame=f"gripper_{active}_tcp",
        joint_limits_deg=_JOINT_LIMITS_DEG,
        active_collision_frames=active_frames,
        active_collision_radii_m=_LINK_RADII_M,
        parked_collision_paths=tuple(
            [f"/yumi/yumi_link_{index}_{inactive}" for index in range(1, 8)]
            + [f"/yumi/gripper_{inactive}_base"]
        ),
        parked_collision_radii_m=_LINK_RADII_M,
        body_collision_spheres=tuple(
            BodyCollisionSphere(center_m=center, radius_m=radius)
            for center, radius in _BODY_SPHERES
        ),
        grasp_local_x_mid_m=(-0.010890611447393894 + 0.024500317871570587) / 2.0,
        grasp_local_y_mid_m=(-0.00485157361254096 + 0.016693616285920143) / 2.0,
        grasp_local_tip_z_m=0.052156250923871994,
        grasp_local_body_z_m=0.025078125414438546,
    )
