"""Technology-neutral RGB-D pose-estimation boundary."""

import time
from typing import Any, Protocol, Tuple

from pydantic import BaseModel, Field

from .perception import ObjectObservation


class CameraFrame(BaseModel):
    frame_id: str
    timestamp_s: float
    color: Any
    depth: Any
    camera_info: Any

    class Config:
        arbitrary_types_allowed = True
        extra = "forbid"


class PoseDetection(BaseModel):
    object_id: str
    position_m: Tuple[float, float, float]
    orientation_xyzw: Tuple[float, float, float, float]
    confidence: float = Field(ge=0.0, le=1.0)


class RgbdPoseEstimator(Protocol):
    def estimate(self, object_id: str, frame: CameraFrame) -> PoseDetection: ...


class RgbdCameraPerception:
    """Converts a replaceable RGB-D estimator result into an observation."""

    def __init__(self, frame_source, estimator: RgbdPoseEstimator, clock=time.time):
        self.frame_source = frame_source
        self.estimator = estimator
        self.clock = clock

    def observe(self, object_id: str) -> ObjectObservation:
        frame = self.frame_source.capture()
        detection = self.estimator.estimate(object_id, frame)
        if detection.object_id != object_id:
            raise ValueError("Pose estimator returned the wrong object_id")
        return ObjectObservation(
            object_id=detection.object_id,
            position_m=detection.position_m,
            orientation_xyzw=detection.orientation_xyzw,
            frame_id=frame.frame_id,
            timestamp_s=frame.timestamp_s,
            confidence=detection.confidence,
            source="rgbd_pose_estimator",
        )
