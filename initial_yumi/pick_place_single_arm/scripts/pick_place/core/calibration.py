"""Validated rigid-frame transforms for calibrated perception."""

import math
from typing import Tuple

from pydantic import BaseModel, model_validator


class RigidTransform(BaseModel):
    """Represent a validated rigid transform between coordinate frames."""
    source_frame: str
    target_frame: str
    translation_m: Tuple[float, float, float]
    rotation_xyzw: Tuple[float, float, float, float]

    class Config:
        """Represent Config."""
        extra = "forbid"

    @model_validator(mode="after")
    def validate_rotation(self):
        """Reject transforms whose quaternion is not normalized.

        Returns:
            The validated transform instance.

        Raises:
            ValueError: If the quaternion norm differs from one.
        """
        norm = math.sqrt(sum(value * value for value in self.rotation_xyzw))
        if abs(norm - 1.0) > 1e-5:
            raise ValueError("rotation_xyzw must be normalized")
        return self


def _quaternion_multiply(a, b):
    """Multiply two quaternions expressed in ``(x, y, z, w)`` order.

    Args:
        a: Left quaternion operand.
        b: Right quaternion operand.

    Returns:
        The Hamilton product in ``(x, y, z, w)`` order.
    """
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def transform_position(position, transform: RigidTransform):
    """Map a three-dimensional point through a rigid-frame transform.

    Args:
        position: Source-frame Cartesian position in metres.
        transform: Rotation and translation from source to target frame.

    Returns:
        Target-frame Cartesian position in metres.
    """
    q = transform.rotation_xyzw
    conjugate = (-q[0], -q[1], -q[2], q[3])
    rotated = _quaternion_multiply(_quaternion_multiply(q, (*position, 0.0)), conjugate)
    return tuple(rotated[index] + transform.translation_m[index] for index in range(3))


def transform_orientation(orientation, transform: RigidTransform):
    """Map an orientation quaternion into the transform's target frame.

    Args:
        orientation: Source-frame quaternion in ``(x, y, z, w)`` order.
        transform: Rotation from source to target frame.

    Returns:
        Target-frame quaternion in ``(x, y, z, w)`` order.
    """
    return _quaternion_multiply(transform.rotation_xyzw, orientation)
