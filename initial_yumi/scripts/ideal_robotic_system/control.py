"""Technology-neutral robot command models."""

from typing import Tuple

from pydantic import BaseModel, Field


class JointPositionCommand(BaseModel):
    positions_deg: Tuple[float, float, float, float, float, float, float]
    stiffness: float = Field(default=9000.0, gt=0.0)
    damping: float = Field(default=900.0, ge=0.0)
    maximum_force: float = Field(default=10000.0, gt=0.0)

    class Config:
        extra = "forbid"


class GripperPositionCommand(BaseModel):
    opening_m: float
    # Values validated by the stage-2 physical hold experiment.  Higher gains
    # and over-closure caused intermittent lateral cube ejection.
    stiffness: float = Field(default=12000.0, gt=0.0)
    damping: float = Field(default=1200.0, ge=0.0)
    maximum_force: float = Field(default=40.0, gt=0.0)

    class Config:
        extra = "forbid"


class RobotCommand(BaseModel):
    arm: JointPositionCommand
    gripper: GripperPositionCommand

    class Config:
        extra = "forbid"
