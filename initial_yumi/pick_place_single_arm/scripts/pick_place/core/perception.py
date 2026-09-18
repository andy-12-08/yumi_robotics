"""Technology-neutral perception data and validation."""

import math
import time
from typing import Optional, Tuple

from pydantic import BaseModel, Field


class ObjectObservation(BaseModel):
    """Describe a timestamped object pose in a named coordinate frame."""
    object_id: str
    position_m: Tuple[float, float, float]
    orientation_xyzw: Tuple[float, float, float, float]
    frame_id: str
    timestamp_s: float
    confidence: float = Field(ge=0.0, le=1.0)
    source: str

    class Config:
        """Represent Config."""
        extra = "forbid"


class ObservationPolicy(BaseModel):
    """Define freshness, confidence, frame, and workspace requirements."""
    expected_frame_id: str
    maximum_age_s: float = Field(gt=0.0)
    minimum_confidence: float = Field(ge=0.0, le=1.0)
    workspace_x_m: Tuple[float, float]
    workspace_y_m: Tuple[float, float]
    workspace_z_m: Tuple[float, float]

    class Config:
        """Represent Config."""
        extra = "forbid"


class ObservationDecision(BaseModel):
    """Describe whether an observation is safe to use for planning."""
    allowed: bool
    reason: Optional[str] = None
    age_s: Optional[float] = None

    class Config:
        """Represent Config."""
        extra = "forbid"


def validate_observation(
    observation: ObjectObservation,
    policy: ObservationPolicy,
    now_s: Optional[float] = None,
) -> ObservationDecision:
    """Validate pose evidence before it enters motion planning.

    Args:
        observation: Detected object pose and provenance.
        policy: Required frame, freshness, confidence, and workspace bounds.
        now_s: Optional Unix timestamp used for deterministic validation.

    Returns:
        An allowed decision or the first validation failure and measured age.
    """
    now = time.time() if now_s is None else float(now_s)
    age = now - observation.timestamp_s
    values = (*observation.position_m, *observation.orientation_xyzw, observation.timestamp_s)
    if not all(math.isfinite(value) for value in values):
        return ObservationDecision(allowed=False, reason="non_finite_observation", age_s=age)
    if observation.frame_id != policy.expected_frame_id:
        return ObservationDecision(allowed=False, reason="unexpected_coordinate_frame", age_s=age)
    if age < -0.05:
        return ObservationDecision(allowed=False, reason="observation_from_future", age_s=age)
    if age > policy.maximum_age_s:
        return ObservationDecision(allowed=False, reason="stale_observation", age_s=age)
    if observation.confidence < policy.minimum_confidence:
        return ObservationDecision(allowed=False, reason="low_confidence", age_s=age)
    x, y, z = observation.position_m
    if not policy.workspace_x_m[0] <= x <= policy.workspace_x_m[1]:
        return ObservationDecision(allowed=False, reason="object_outside_x_workspace", age_s=age)
    if not policy.workspace_y_m[0] <= y <= policy.workspace_y_m[1]:
        return ObservationDecision(allowed=False, reason="object_outside_y_workspace", age_s=age)
    if not policy.workspace_z_m[0] <= z <= policy.workspace_z_m[1]:
        return ObservationDecision(allowed=False, reason="object_outside_z_workspace", age_s=age)
    return ObservationDecision(allowed=True, age_s=age)
