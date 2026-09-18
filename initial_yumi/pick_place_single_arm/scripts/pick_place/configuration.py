"""Typed schema and loader for the single production configuration."""

from functools import lru_cache
from pathlib import Path
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator
from project_paths import discover_project_root, resolve_project_path, resolve_yumi_asset


PROJECT_ROOT = discover_project_root(__file__)
PRODUCTION_CONFIG_PATH = resolve_project_path(
    "config/yumi_pick_place_config.json",
    project_root=PROJECT_ROOT,
    description="production configuration",
    must_exist=True,
)


class FrozenConfigModel(BaseModel):
    """Base model for immutable production configuration."""
    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)


RgbChannel = Annotated[float, Field(ge=0.0, le=1.0)]


class CubeConfig(FrozenConfigModel):
    """Physical and visual cube configuration."""
    size_m: float = Field(gt=0.0)
    mass_kg: float = Field(ge=0.010, le=0.100)
    color_rgb: tuple[RgbChannel, RgbChannel, RgbChannel]
    static_friction: float = Field(ge=0.1, le=2.0)
    dynamic_friction: float = Field(ge=0.1, le=2.0)
    contact_offset_m: float = Field(ge=0.0)


class GripperConfig(FrozenConfigModel):
    """Validated gripper targets and PhysX drive gains."""

    open_m: float
    closed_m: float
    place_release_m: float
    stiffness: float = Field(gt=0.0)
    damping: float = Field(gt=0.0)
    maximum_force: float = Field(gt=0.0)


class TaskSequenceConfig(FrozenConfigModel):
    """Shared frame counts for one pick-and-place attempt."""

    settle_open_frames: int = Field(gt=0)
    close_frames: int = Field(gt=0)
    lift_frames: int = Field(gt=0)
    transport_frames: int = Field(gt=0)
    lower_frames: int = Field(gt=0)
    place_hold_frames: int = Field(gt=0)
    release_frames: int = Field(gt=0)
    retreat_frames: int = Field(gt=0)
    final_settle_frames: int = Field(gt=0)
    control_period_s: float = Field(gt=0.0)


class VerificationConfig(FrozenConfigModel):
    """Physical grasp and final-placement acceptance thresholds."""

    placement_tolerance_m: float = Field(gt=0.0)
    maximum_pad_distance_m: float = Field(gt=0.0)
    maximum_finger_imbalance_m: float = Field(gt=0.0)
    minimum_lifted_cube_z_m: float
    near_target_recovery_radius_m: float = Field(gt=0.0)
    close_check_fraction: float = Field(gt=0.0, lt=1.0)
    lift_check_fraction: float = Field(gt=0.0, lt=1.0)


class IkConfig(FrozenConfigModel):
    """Shared inverse-kinematics and physical TCP parameters."""

    tcp_local_offset_m: tuple[float, float, float]
    contact_settle_offset_m: float
    grasp_xy_correction_m: tuple[float, float]
    position_tolerance_m: float = Field(gt=0.0)
    orientation_tolerance_rad: float = Field(gt=0.0)
    pickup_fallback_tolerance_m: float = Field(gt=0.0)
    other_fallback_tolerance_m: float = Field(gt=0.0)
    maximum_stable_deviation_deg: float | None = Field(default=None, gt=0.0)
    maximum_iterations: int = Field(gt=0)
    step_limit_rad: float = Field(gt=0.0)
    damping: float = Field(gt=0.0)
    orientation_weight_m_per_rad: float = Field(gt=0.0)
    descent_step_m: float = Field(gt=0.0)


class SafetyConfig(FrozenConfigModel):
    """Command-step and gripper bounds enforced before actuation."""

    gripper_limits_m: tuple[float, float]
    maximum_joint_step_deg: float = Field(gt=0.0)
    maximum_gripper_step_m: float = Field(gt=0.0)


class DynamicsConfig(FrozenConfigModel):
    """Per-joint trajectory limits used by dynamic preflight."""

    maximum_velocity_deg_s: tuple[float, float, float, float, float, float, float]
    maximum_acceleration_deg_s2: tuple[float, float, float, float, float, float, float]
    maximum_jerk_deg_s3: tuple[float, float, float, float, float, float, float]


class CollisionConfig(FrozenConfigModel):
    """Shared TCP and link-clearance preflight settings."""

    planner_transit_margin_m: float = Field(ge=0.0)
    minimum_tcp_z_m: float
    samples_per_segment: int = Field(gt=0)
    minimum_link_clearance_m: float = Field(ge=0.0)


class PerceptionRuntimeConfig(FrozenConfigModel):
    """Runtime segmentation and temporal stabilization settings."""

    minimum_pixels: int = Field(gt=0)
    stabilization_samples: int = Field(gt=0)
    upper_field_stabilization_samples: int = Field(gt=0)


class CameraRuntimeConfig(FrozenConfigModel):
    """Shared camera clipping and recovery settings."""

    near_clip_m: float = Field(gt=0.0)
    far_clip_m: float = Field(gt=0.0)
    maximum_startup_refreshes: int = Field(ge=0)
    startup_refresh_frame: int = Field(gt=0)


class PlanningConfig(FrozenConfigModel):
    """Attempt supervision and adaptive grasp-search settings."""

    maximum_attempts: int = Field(gt=0)
    maximum_execution_frames: int = Field(gt=0)
    adaptive_pick_tilt_angles_deg: tuple[float, ...]
    adaptive_pick_tilt_azimuths_deg: tuple[float, ...]


class SharedConfig(FrozenConfigModel):
    """Configuration shared by both production arms."""
    placement_target_xy_m: tuple[float, float]
    maximum_camera_association_distance_m: float = Field(gt=0.0)
    camera_detection_roi_half_width_m: float = Field(gt=0.02, le=0.10)
    dispatcher_workspace_tolerance_m: float = Field(gt=0.0, le=0.02)
    dispatcher_boundary_clearance_m: float = Field(ge=0.0, le=0.10)
    dispatcher_minimum_sample_separation_m: float = Field(gt=0.0, le=1.0)
    cube: CubeConfig
    gripper: GripperConfig
    task_sequence: TaskSequenceConfig
    verification: VerificationConfig
    ik: IkConfig
    safety: SafetyConfig
    dynamics: DynamicsConfig
    collision: CollisionConfig
    perception: PerceptionRuntimeConfig
    camera: CameraRuntimeConfig
    planning: PlanningConfig


class ArmConfig(FrozenConfigModel):
    """Validated runtime configuration for one arm."""
    qualified_workspace_dataset: str = Field(min_length=1)
    camera_relative_position_m: tuple[float, float, float]
    initial_cube_xy_m: tuple[float, float]
    fixed_park_deg: tuple[float, float, float, float, float, float, float]
    camera_xy_calibration_m: tuple[float, float]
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

    @field_validator("qualified_workspace_dataset")
    @classmethod
    def workspace_dataset_must_be_portable(cls, value: str) -> str:
        """Validate and normalize a workspace-dataset reference.

        Args:
            value: Dataset path supplied by the arm configuration.

        Returns:
            A normalized, project-relative POSIX path ending in ``.json``.

        Raises:
            ValueError: If the path is absolute, escapes through a parent
                directory, or does not identify a JSON file.
        """
        candidate = Path(value)
        if candidate.is_absolute() or ".." in candidate.parts:
            raise ValueError("qualified workspace dataset must be project-relative")
        if candidate.suffix.lower() != ".json":
            raise ValueError("qualified workspace dataset must be a JSON file")
        return candidate.as_posix()


class ArmsConfig(FrozenConfigModel):
    """Left and right arm configuration container."""
    right: ArmConfig
    left: ArmConfig


class ProductionConfig(FrozenConfigModel):
    """Top-level production configuration schema."""
    schema_version: Literal[1]
    name: str = Field(min_length=1)
    shared: SharedConfig
    arms: ArmsConfig


@lru_cache(maxsize=1)
def load_production_config() -> ProductionConfig:
    """Load and validate the authoritative production configuration."""
    return ProductionConfig.model_validate_json(
        PRODUCTION_CONFIG_PATH.read_text(encoding="utf-8")
    )


def validate_production_resources() -> dict[str, str]:
    """Resolve every repository-owned input required by production.

    Returns:
        Mapping from resource role to its resolved absolute filesystem path.

    Raises:
        FileNotFoundError: If the configuration, either qualified-workspace
            dataset, or the YuMi URDF cannot be found.
        ValueError: If the production configuration fails schema validation.
    """
    config = load_production_config()
    resources = {"configuration": PRODUCTION_CONFIG_PATH}
    for arm_name in ("right", "left"):
        arm = getattr(config.arms, arm_name)
        resources[f"{arm_name}_workspace"] = resolve_project_path(
            arm.qualified_workspace_dataset,
            project_root=PROJECT_ROOT,
            description=f"{arm_name} qualified workspace dataset",
            must_exist=True,
        )
    resources["yumi_urdf"] = resolve_yumi_asset(
        "yumi_description/urdf/yumi.urdf",
        project_root=PROJECT_ROOT,
        must_exist=True,
    )
    return {name: str(path) for name, path in resources.items()}
