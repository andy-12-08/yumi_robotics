"""Small geometry and USD-attribute helpers shared by the manipulation stack."""

from collections.abc import Iterable, Sequence
from typing import Any

from pxr import Gf, Usd, UsdGeom


Vector3 = tuple[float, float, float]
Bounds = tuple[Vector3, Vector3]


def minimum_jerk(value: float) -> float:
    """Map a normalized time value to a smooth quintic trajectory value.

    Args:
        value: Normalized time. Values outside ``[0, 1]`` are clamped.

    Returns:
        Smooth interpolation value in ``[0, 1]`` with zero endpoint velocity
        and acceleration.
    """
    clamped = min(max(float(value), 0.0), 1.0)
    return 10.0 * clamped**3 - 15.0 * clamped**4 + 6.0 * clamped**5


def interpolate(
    first: Sequence[float], second: Sequence[float], alpha: float
) -> tuple[float, ...]:
    """Linearly interpolate two equally sized numeric sequences.

    Args:
        first: Values at ``alpha == 0``.
        second: Values at ``alpha == 1``.
        alpha: Interpolation fraction.

    Returns:
        Interpolated values as an immutable tuple.

    Raises:
        ValueError: If the input sequences have different lengths.
    """
    if len(first) != len(second):
        raise ValueError("interpolation inputs must have equal lengths")
    return tuple(float(a + alpha * (b - a)) for a, b in zip(first, second))


def bounds_center(prim: Usd.Prim) -> Vector3:
    """Return the center of a prim's world-aligned visible bounds.

    Args:
        prim: Valid USD prim whose visible bounds should be measured.

    Returns:
        World-space center in metres.
    """
    midpoint = _aligned_bounds(prim).GetMidpoint()
    return tuple(float(value) for value in midpoint)


def bounds_min_max(prim: Usd.Prim) -> Bounds:
    """Return the minimum and maximum corners of world-aligned bounds.

    Args:
        prim: Valid USD prim whose visible bounds should be measured.

    Returns:
        ``(minimum, maximum)`` world-space corners in metres.
    """
    box = _aligned_bounds(prim)
    return (
        tuple(float(value) for value in box.GetMin()),
        tuple(float(value) for value in box.GetMax()),
    )


def bounds_distance(first: Usd.Prim, second: Usd.Prim) -> float:
    """Measure separation between two world-aligned bounding boxes.

    Args:
        first: First USD prim.
        second: Second USD prim.

    Returns:
        Euclidean separation in metres, or zero when the bounds overlap.
    """
    first_min, first_max = bounds_min_max(first)
    second_min, second_max = bounds_min_max(second)
    gaps = (
        max(0.0, first_min[index] - second_max[index], second_min[index] - first_max[index])
        for index in range(3)
    )
    return float(sum(value * value for value in gaps) ** 0.5)


def set_attribute(
    prim: Usd.Prim, name: str, value: Any, value_type: Any
) -> None:
    """Set a USD attribute, creating it when the schema did not author it.

    Args:
        prim: Prim that owns the attribute.
        name: Fully qualified USD attribute name.
        value: Value to author.
        value_type: Corresponding ``Sdf.ValueTypeNames`` entry.

    Returns:
        None.
    """
    attribute = prim.GetAttribute(name)
    if not attribute:
        attribute = prim.CreateAttribute(name, value_type)
    attribute.Set(value)


def _aligned_bounds(prim: Usd.Prim) -> Gf.Range3d:
    """Compute one prim's world-aligned visible range.

    Args:
        prim: Valid USD prim.

    Returns:
        World-aligned bounding range.
    """
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    return cache.ComputeWorldBound(prim).ComputeAlignedBox()
