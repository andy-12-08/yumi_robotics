"""Sampled joint-trajectory dynamic-limit validation."""

import math
from typing import List, Optional, Tuple

from pydantic import BaseModel, Field


Seven = Tuple[float, float, float, float, float, float, float]


class DynamicLimitPolicy(BaseModel):
    """Define per-joint velocity, acceleration, and jerk limits."""
    maximum_velocity_deg_s: Seven
    maximum_acceleration_deg_s2: Seven
    maximum_jerk_deg_s3: Seven
    control_period_s: float = Field(gt=0.0)

    class Config:
        """Represent Config."""
        extra = "forbid"


class DynamicLimitReport(BaseModel):
    """Record trajectory-dynamics validation and its first violation."""
    allowed: bool
    reason: Optional[str] = None
    joint_index: Optional[int] = None
    sample_index: Optional[int] = None
    observed_value: Optional[float] = None
    allowed_value: Optional[float] = None
    maximum_velocity_deg_s: Seven
    maximum_acceleration_deg_s2: Seven
    maximum_jerk_deg_s3: Seven
    sample_count: int

    class Config:
        """Represent Config."""
        extra = "forbid"


def _maximum_absolute(rows, width=7):
    """Find the largest absolute sample value for every joint column.

    Args:
        rows: Sample rows containing one value per joint.
        width: Number of joint columns to evaluate.

    Returns:
        Per-joint maximum absolute values, with zero for empty columns.
    """
    return tuple(max((abs(row[index]) for row in rows), default=0.0) for index in range(width))


def validate_joint_dynamics(positions_deg: List[Seven], policy: DynamicLimitPolicy) -> DynamicLimitReport:
    """Check a sampled joint path against velocity, acceleration, and jerk limits.

    Finite differences are evaluated at the policy control period. Validation
    stops at the first violating sample while the report retains the maximum
    value observed for every joint and derivative order.

    Args:
        positions_deg: Ordered seven-joint position samples in degrees.
        policy: Per-joint dynamic limits and sampling period.

    Returns:
        A report describing acceptance or the first detected violation.
    """
    dt = policy.control_period_s
    if not positions_deg:
        zeros = (0.0,) * 7
        return DynamicLimitReport(
            allowed=False, reason="empty_trajectory", maximum_velocity_deg_s=zeros,
            maximum_acceleration_deg_s2=zeros, maximum_jerk_deg_s3=zeros, sample_count=0,
        )
    if not all(math.isfinite(value) for row in positions_deg for value in row):
        zeros = (0.0,) * 7
        return DynamicLimitReport(
            allowed=False, reason="non_finite_trajectory", maximum_velocity_deg_s=zeros,
            maximum_acceleration_deg_s2=zeros, maximum_jerk_deg_s3=zeros,
            sample_count=len(positions_deg),
        )
    velocities = [tuple((b[j] - a[j]) / dt for j in range(7)) for a, b in zip(positions_deg, positions_deg[1:])]
    accelerations = [tuple((b[j] - a[j]) / dt for j in range(7)) for a, b in zip(velocities, velocities[1:])]
    jerks = [tuple((b[j] - a[j]) / dt for j in range(7)) for a, b in zip(accelerations, accelerations[1:])]
    maxima = (_maximum_absolute(velocities), _maximum_absolute(accelerations), _maximum_absolute(jerks))
    for reason, rows, limits in (
        ("joint_velocity_limit_violation", velocities, policy.maximum_velocity_deg_s),
        ("joint_acceleration_limit_violation", accelerations, policy.maximum_acceleration_deg_s2),
        ("joint_jerk_limit_violation", jerks, policy.maximum_jerk_deg_s3),
    ):
        for sample_index, row in enumerate(rows):
            for joint_index, value in enumerate(row):
                if abs(value) > limits[joint_index] + 1e-9:
                    return DynamicLimitReport(
                        allowed=False, reason=reason, joint_index=joint_index,
                        sample_index=sample_index, observed_value=abs(value),
                        allowed_value=limits[joint_index], maximum_velocity_deg_s=maxima[0],
                        maximum_acceleration_deg_s2=maxima[1], maximum_jerk_deg_s3=maxima[2],
                        sample_count=len(positions_deg),
                    )
    return DynamicLimitReport(
        allowed=True, maximum_velocity_deg_s=maxima[0], maximum_acceleration_deg_s2=maxima[1],
        maximum_jerk_deg_s3=maxima[2], sample_count=len(positions_deg),
    )
