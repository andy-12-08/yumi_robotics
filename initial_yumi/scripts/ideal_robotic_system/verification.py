"""Task-outcome verification independent of simulator and controller."""

from typing import Optional

from pydantic import BaseModel, Field


class LiftVerificationPolicy(BaseModel):
    minimum_object_z_m: float = Field(ge=0.0)
    maximum_tool_distance_m: float = Field(gt=0.0)


class LiftVerification(BaseModel):
    passed: bool
    reason: Optional[str] = None


def verify_lift(object_z_m: float, tool_distance_m: float, policy: LiftVerificationPolicy):
    if object_z_m < policy.minimum_object_z_m:
        return LiftVerification(passed=False, reason="object_not_lifted")
    if tool_distance_m > policy.maximum_tool_distance_m:
        return LiftVerification(passed=False, reason="object_dropped_or_grip_lost")
    return LiftVerification(passed=True)
