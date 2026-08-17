"""Technology-neutral trajectory preflight models and checks."""

import math
from typing import List, Optional, Tuple

from pydantic import BaseModel, Field


class TcpTrajectorySample(BaseModel):
    segment: str
    fraction: float = Field(ge=0.0, le=1.0)
    position_m: Tuple[float, float, float]

    class Config:
        extra = "forbid"


class SphericalObstacle(BaseModel):
    name: str
    center_m: Tuple[float, float, float]
    radius_m: float = Field(gt=0.0)

    class Config:
        extra = "forbid"


class CollisionPreflightPolicy(BaseModel):
    workspace_x_m: Tuple[float, float]
    workspace_y_m: Tuple[float, float]
    minimum_tcp_z_m: float
    maximum_tcp_z_m: float
    samples_per_segment: int = Field(ge=2)
    tcp_clearance_radius_m: float = Field(default=0.0, ge=0.0)
    spherical_obstacles: Tuple[SphericalObstacle, ...] = ()

    class Config:
        extra = "forbid"


class CollisionPreflightReport(BaseModel):
    allowed: bool
    reason: Optional[str] = None
    sample_count: int
    minimum_observed_tcp_z_m: Optional[float] = None
    violating_sample: Optional[TcpTrajectorySample] = None
    colliding_obstacle: Optional[str] = None
    checked_geometry: str = "tcp_workspace_and_table_clearance"

    class Config:
        extra = "forbid"


def validate_tcp_trajectory(
    samples: List[TcpTrajectorySample], policy: CollisionPreflightPolicy
) -> CollisionPreflightReport:
    minimum_z = min((sample.position_m[2] for sample in samples), default=None)
    for sample in samples:
        x, y, z = sample.position_m
        if not all(math.isfinite(value) for value in (x, y, z)):
            return CollisionPreflightReport(
                allowed=False, reason="non_finite_tcp_sample", sample_count=len(samples),
                minimum_observed_tcp_z_m=minimum_z, violating_sample=sample,
            )
        if not policy.workspace_x_m[0] <= x <= policy.workspace_x_m[1]:
            return CollisionPreflightReport(
                allowed=False, reason="tcp_outside_x_workspace", sample_count=len(samples),
                minimum_observed_tcp_z_m=minimum_z, violating_sample=sample,
            )
        if not policy.workspace_y_m[0] <= y <= policy.workspace_y_m[1]:
            return CollisionPreflightReport(
                allowed=False, reason="tcp_outside_y_workspace", sample_count=len(samples),
                minimum_observed_tcp_z_m=minimum_z, violating_sample=sample,
            )
        if z < policy.minimum_tcp_z_m:
            return CollisionPreflightReport(
                allowed=False, reason="tcp_table_clearance_violation", sample_count=len(samples),
                minimum_observed_tcp_z_m=minimum_z, violating_sample=sample,
            )
        if z > policy.maximum_tcp_z_m:
            return CollisionPreflightReport(
                allowed=False, reason="tcp_above_z_workspace", sample_count=len(samples),
                minimum_observed_tcp_z_m=minimum_z, violating_sample=sample,
            )
        for obstacle in policy.spherical_obstacles:
            distance = math.sqrt(
                sum((value - center) ** 2 for value, center in zip((x, y, z), obstacle.center_m))
            )
            if distance < obstacle.radius_m + policy.tcp_clearance_radius_m:
                return CollisionPreflightReport(
                    allowed=False, reason="tcp_obstacle_clearance_violation", sample_count=len(samples),
                    minimum_observed_tcp_z_m=minimum_z, violating_sample=sample,
                    colliding_obstacle=obstacle.name,
                    checked_geometry="tcp_sphere_workspace_table_and_obstacles",
                )
    return CollisionPreflightReport(
        allowed=True, sample_count=len(samples), minimum_observed_tcp_z_m=minimum_z,
        checked_geometry=(
            "tcp_sphere_workspace_table_and_obstacles"
            if policy.spherical_obstacles else "tcp_workspace_and_table_clearance"
        ),
    )
