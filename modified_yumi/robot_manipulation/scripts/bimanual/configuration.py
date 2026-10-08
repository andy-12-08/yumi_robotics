"""Validated configuration for coordinated YuMi manipulation."""

from pathlib import Path

from pydantic import BaseModel, ConfigDict, Field, model_validator


class PhaseFrames(BaseModel):
    """Number of simulation frames allocated to each task phase."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    approach: int = Field(gt=0)
    descend: int = Field(gt=0)
    close: int = Field(gt=0)
    lift: int = Field(gt=0)
    transport: int = Field(gt=0)
    lower: int = Field(gt=0)
    release: int = Field(gt=0)
    retreat: int = Field(gt=0)
    park: int = Field(gt=0)


class BimanualTaskConfig(BaseModel):
    """Physical, safety, and timing settings for one coordinated task."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    stage_path: Path
    robot_root_path: str
    object_path: str
    housing_path: str
    fixture_path: str
    destination_bin_path: str
    source_center_m: tuple[float, float, float]
    destination_center_m: tuple[float, float, float]
    object_dimensions_m: tuple[float, float, float]
    left_grasp_offset_m: tuple[float, float, float]
    left_grasp_rotation: tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
    ]
    right_grasp_offset_m: tuple[float, float, float]
    pregrasp_clearance_m: float = Field(gt=0.0)
    lift_clearance_m: float = Field(gt=0.0)
    bin_release_height_m: float
    open_gripper_m: float = Field(ge=0.0)
    closed_gripper_m: float = Field(ge=0.0)
    gripper_force_n: float = Field(gt=0.0)
    maximum_joint_step_deg: float = Field(gt=0.0)
    maximum_total_joint_rotation_deg: float = Field(gt=0.0, le=180.0)
    minimum_robot_clearance_m: float = Field(gt=0.0)
    phase_frames: PhaseFrames
    left_park_pose_deg: tuple[float, float, float, float, float, float, float]
    right_park_pose_deg: tuple[float, float, float, float, float, float, float]

    @model_validator(mode="after")
    def validate_gripper_range(self) -> "BimanualTaskConfig":
        """Reject a closed target that is not smaller than the open target.

        Returns:
            The validated immutable configuration.

        Raises:
            ValueError: If the closed target is not below the open target.
        """
        if self.closed_gripper_m >= self.open_gripper_m:
            raise ValueError("closed_gripper_m must be smaller than open_gripper_m")
        return self


def load_config(path: Path) -> BimanualTaskConfig:
    """Load and validate the bimanual task configuration.

    Args:
        path: JSON configuration path.

    Returns:
        Immutable validated task configuration.
    """
    return BimanualTaskConfig.model_validate_json(path.read_text(encoding="utf-8"))
