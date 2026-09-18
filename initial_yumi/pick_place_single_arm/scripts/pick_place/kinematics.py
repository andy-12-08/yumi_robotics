"""Host-compatible joint and rotation mathematics."""

import math
import numpy as np

from pick_place.core.interpolation import interpolate_values


def clamp(value, lower, upper):
    """Clamp a numeric value to inclusive lower and upper bounds.

    Args:
        value: Numeric value to constrain.
        lower: Minimum permitted value.
        upper: Maximum permitted value.

    Returns:
        ``value`` constrained to the closed interval ``[lower, upper]``.
    """
    return min(max(value, lower), upper)


def lerp_pose(start, goal, alpha):
    """Interpolate corresponding joints between two poses.

    Args:
        start: Starting joint values.
        goal: Goal joint values with matching length.
        alpha: Normalized interpolation progress.

    Returns:
        Interpolated joint values as a mutable list.
    """
    return list(interpolate_values(start, goal, alpha))


def deg_to_rad(pose):
    """Convert every joint value in a pose from degrees to radians.

    Args:
        pose: Joint values expressed in degrees.

    Returns:
        Joint values expressed in radians.
    """
    return [math.radians(float(value)) for value in pose]


def rad_to_deg(pose):
    """Convert every joint value in a pose from radians to degrees.

    Args:
        pose: Joint values expressed in radians.

    Returns:
        Joint values expressed in degrees.
    """
    return [math.degrees(float(value)) for value in pose]


def vector_distance(first, second):
    """Calculate Euclidean distance between equal-length numeric vectors.

    Args:
        first: First numeric vector.
        second: Second numeric vector.

    Returns:
        Scalar Euclidean separation.
    """
    return float(sum((float(a) - float(b)) ** 2 for a, b in zip(first, second)) ** 0.5)


def max_abs_joint_delta(first, second):
    """Find the largest per-joint absolute difference between poses.

    Args:
        first: First joint pose.
        second: Second joint pose.

    Returns:
        Maximum absolute joint difference in the inputs' angular unit.
    """
    return max(abs(float(a) - float(b)) for a, b in zip(first, second))


def axis_angle_rotation(axis, angle_rad):
    """Construct a three-dimensional rotation matrix from axis-angle data.

    Args:
        axis: Three-component rotation axis; normalization is performed here.
        angle_rad: Right-handed rotation angle in radians.

    Returns:
        A ``3 x 3`` NumPy rotation matrix.
    """
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    cosine = math.cos(angle_rad)
    sine = math.sin(angle_rad)
    complement = 1.0 - cosine
    return np.array([
        [complement*x*x+cosine, complement*x*y-sine*z, complement*x*z+sine*y],
        [complement*x*y+sine*z, complement*y*y+cosine, complement*y*z-sine*x],
        [complement*x*z-sine*y, complement*y*z+sine*x, complement*z*z+cosine],
    ], dtype=float)
