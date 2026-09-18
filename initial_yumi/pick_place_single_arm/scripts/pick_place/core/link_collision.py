"""Sampled full-link sphere collision validation."""

import math
from typing import Optional

from pydantic import BaseModel, Field

from .planning import SphericalObstacle


class LinkSphere(BaseModel):
    """Approximate one robot-link region by a world-frame sphere."""
    link_name: str
    center_m: tuple[float, float, float]
    radius_m: float = Field(gt=0.0)
    participates_in_self_collision: bool = True


class LinkGeometrySample(BaseModel):
    """Store spherical link geometry at one trajectory fraction."""
    segment: str
    fraction: float = Field(ge=0.0, le=1.0)
    links: tuple[LinkSphere, ...]


class LinkCollisionPolicy(BaseModel):
    """Define clearance and exclusion rules for full-link collision checks."""
    minimum_clearance_m: float = Field(default=0.005, ge=0.0)
    table_z_m: float = 0.0
    obstacles: tuple[SphericalObstacle, ...] = ()
    excluded_self_pairs: tuple[tuple[str, str], ...] = ()
    excluded_obstacle_pairs: tuple[tuple[str, str], ...] = ()


class LinkCollisionReport(BaseModel):
    """Record the first link, table, body, or parked-arm collision."""
    allowed: bool
    reason: Optional[str] = None
    sample_count: int
    segment: Optional[str] = None
    fraction: Optional[float] = None
    link_a: Optional[str] = None
    link_b_or_obstacle: Optional[str] = None
    minimum_clearance_m: Optional[float] = None


def distance(a, b):
    """Calculate Euclidean separation between two world-frame points.

    Args:
        a: First Cartesian point in metres.
        b: Second Cartesian point in metres.

    Returns:
        Straight-line separation in metres.
    """
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def _failure(sample, count, reason, first, second, clearance):
    """Build a report for the first detected clearance violation.

    Args:
        sample: Trajectory sample at which the violation occurred.
        count: Total number of trajectory samples evaluated.
        reason: Stable machine-readable violation code.
        first: Name of the first colliding link.
        second: Name of the other link or obstacle.
        clearance: Signed surface clearance in metres.

    Returns:
        Rejected collision report containing diagnostic evidence.
    """
    return LinkCollisionReport(
        allowed=False, reason=reason, sample_count=count, segment=sample.segment,
        fraction=sample.fraction, link_a=first, link_b_or_obstacle=second,
        minimum_clearance_m=clearance,
    )


def _check_environment(sample, link, policy, count):
    """Check one link sphere against the table and static obstacles.

    Args:
        sample: Current full-link trajectory sample.
        link: Link sphere being evaluated.
        policy: Clearance thresholds, obstacles, and exclusions.
        count: Total number of trajectory samples.

    Returns:
        Minimum observed clearance and an optional rejection report.
    """
    clearance = link.center_m[2] - link.radius_m - policy.table_z_m
    if clearance < policy.minimum_clearance_m:
        return clearance, _failure(sample, count, "link_table_clearance_violation", link.link_name, "table", clearance)
    minimum = clearance
    for obstacle in policy.obstacles:
        if any(link.link_name.startswith(a) and obstacle.name.startswith(b) for a, b in policy.excluded_obstacle_pairs):
            continue
        clearance = distance(link.center_m, obstacle.center_m) - link.radius_m - obstacle.radius_m
        minimum = min(minimum, clearance)
        if clearance < policy.minimum_clearance_m:
            return minimum, _failure(sample, count, "link_obstacle_clearance_violation", link.link_name, obstacle.name, clearance)
    return minimum, None


def _check_self_collision(sample, policy, excluded, count):
    """Check participating, non-excluded link pairs for self-collision.

    Args:
        sample: Current full-link trajectory sample.
        policy: Clearance threshold and collision rules.
        excluded: Canonical link pairs intentionally excluded from checking.
        count: Total number of trajectory samples.

    Returns:
        Minimum observed clearance and an optional rejection report.
    """
    minimum = float("inf")
    for index, first in enumerate(sample.links):
        for second in sample.links[index + 1:]:
            if not first.participates_in_self_collision or not second.participates_in_self_collision:
                continue
            if tuple(sorted((first.link_name, second.link_name))) in excluded:
                continue
            clearance = distance(first.center_m, second.center_m) - first.radius_m - second.radius_m
            minimum = min(minimum, clearance)
            if clearance < policy.minimum_clearance_m:
                return minimum, _failure(sample, count, "robot_self_collision", first.link_name, second.link_name, clearance)
    return minimum, None


def validate_link_trajectory(samples, policy: LinkCollisionPolicy):
    """Validate table, obstacle, and self-clearance for sampled link geometry.

    Args:
        samples: Ordered world-frame spherical link geometry.
        policy: Clearance thresholds, obstacles, and allowed exclusions.

    Returns:
        The first violation or the minimum clearance observed in metres.
    """
    excluded = {tuple(sorted(pair)) for pair in policy.excluded_self_pairs}
    observed_minimum = float("inf")
    count = len(samples)
    for sample in samples:
        for link in sample.links:
            clearance, failure = _check_environment(sample, link, policy, count)
            observed_minimum = min(observed_minimum, clearance)
            if failure:
                return failure
        clearance, failure = _check_self_collision(sample, policy, excluded, count)
        observed_minimum = min(observed_minimum, clearance)
        if failure:
            return failure
    return LinkCollisionReport(
        allowed=True, sample_count=count,
        minimum_clearance_m=None if observed_minimum == float("inf") else observed_minimum,
    )
