"""Sampled full-link sphere collision validation."""

import math
from typing import Optional

from pydantic import BaseModel, Field

from .planning import SphericalObstacle


class LinkSphere(BaseModel):
    link_name: str
    center_m: tuple[float, float, float]
    radius_m: float = Field(gt=0.0)


class LinkGeometrySample(BaseModel):
    segment: str
    fraction: float = Field(ge=0.0, le=1.0)
    links: tuple[LinkSphere, ...]


class LinkCollisionPolicy(BaseModel):
    minimum_clearance_m: float = Field(default=0.005, ge=0.0)
    table_z_m: float = 0.0
    obstacles: tuple[SphericalObstacle, ...] = ()
    excluded_self_pairs: tuple[tuple[str, str], ...] = ()


class LinkCollisionReport(BaseModel):
    allowed: bool
    reason: Optional[str] = None
    sample_count: int
    segment: Optional[str] = None
    fraction: Optional[float] = None
    link_a: Optional[str] = None
    link_b_or_obstacle: Optional[str] = None
    minimum_clearance_m: Optional[float] = None


def distance(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def validate_link_trajectory(samples, policy: LinkCollisionPolicy):
    excluded = {tuple(sorted(pair)) for pair in policy.excluded_self_pairs}
    observed_minimum = float("inf")
    for sample in samples:
        for link in sample.links:
            table_clearance = link.center_m[2] - link.radius_m - policy.table_z_m
            observed_minimum = min(observed_minimum, table_clearance)
            if table_clearance < policy.minimum_clearance_m:
                return LinkCollisionReport(
                    allowed=False, reason="link_table_clearance_violation", sample_count=len(samples),
                    segment=sample.segment, fraction=sample.fraction, link_a=link.link_name,
                    link_b_or_obstacle="table", minimum_clearance_m=table_clearance,
                )
            for obstacle in policy.obstacles:
                clearance = distance(link.center_m, obstacle.center_m) - link.radius_m - obstacle.radius_m
                observed_minimum = min(observed_minimum, clearance)
                if clearance < policy.minimum_clearance_m:
                    return LinkCollisionReport(
                        allowed=False, reason="link_obstacle_clearance_violation", sample_count=len(samples),
                        segment=sample.segment, fraction=sample.fraction, link_a=link.link_name,
                        link_b_or_obstacle=obstacle.name, minimum_clearance_m=clearance,
                    )
        for index, first in enumerate(sample.links):
            for second in sample.links[index + 1:]:
                if tuple(sorted((first.link_name, second.link_name))) in excluded:
                    continue
                clearance = distance(first.center_m, second.center_m) - first.radius_m - second.radius_m
                observed_minimum = min(observed_minimum, clearance)
                if clearance < policy.minimum_clearance_m:
                    return LinkCollisionReport(
                        allowed=False, reason="robot_self_collision", sample_count=len(samples),
                        segment=sample.segment, fraction=sample.fraction, link_a=first.link_name,
                        link_b_or_obstacle=second.link_name, minimum_clearance_m=clearance,
                    )
    return LinkCollisionReport(
        allowed=True, sample_count=len(samples),
        minimum_clearance_m=None if observed_minimum == float("inf") else observed_minimum,
    )
