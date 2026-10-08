"""Technology-neutral models for synchronized dual-arm plans."""

from pydantic import BaseModel, ConfigDict, Field


class ArmTarget(BaseModel):
    """One arm's Cartesian target and preferred joint seed."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    position_m: tuple[float, float, float]
    rotation: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]
    seed_pose_deg: tuple[float, float, float, float, float, float, float]


class BimanualWaypoint(BaseModel):
    """Synchronized target for both arms at one object-motion phase."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    phase: str
    object_center_m: tuple[float, float, float]
    left: ArmTarget
    right: ArmTarget
    gripper_opening_m: float = Field(ge=0.0)


class JointWaypoint(BaseModel):
    """Validated synchronized seven-joint target for both YuMi arms."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    phase: str
    left_pose_deg: tuple[float, float, float, float, float, float, float]
    right_pose_deg: tuple[float, float, float, float, float, float, float]
    gripper_opening_m: float
    frames: int = Field(gt=0)

