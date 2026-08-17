"""Validated rigid-frame transforms for calibrated perception."""

import math
from typing import Tuple

from pydantic import BaseModel, model_validator


class RigidTransform(BaseModel):
    source_frame: str
    target_frame: str
    translation_m: Tuple[float, float, float]
    rotation_xyzw: Tuple[float, float, float, float]

    class Config:
        extra = "forbid"

    @model_validator(mode="after")
    def validate_rotation(self):
        norm = math.sqrt(sum(value * value for value in self.rotation_xyzw))
        if abs(norm - 1.0) > 1e-5:
            raise ValueError("rotation_xyzw must be normalized")
        return self


def _quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def transform_position(position, transform: RigidTransform):
    q = transform.rotation_xyzw
    conjugate = (-q[0], -q[1], -q[2], q[3])
    rotated = _quaternion_multiply(_quaternion_multiply(q, (*position, 0.0)), conjugate)
    return tuple(rotated[index] + transform.translation_m[index] for index in range(3))


def transform_orientation(orientation, transform: RigidTransform):
    return _quaternion_multiply(transform.rotation_xyzw, orientation)
