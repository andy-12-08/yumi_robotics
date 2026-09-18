"""Technology-neutral RGB-D pose-estimation boundary."""

import time
import math
from statistics import median
from typing import Any, Protocol, Tuple

from pydantic import BaseModel, ConfigDict, Field

from .perception import ObjectObservation


class CameraFrame(BaseModel):
    """Store synchronized color, depth, calibration, frame, and timestamp data."""
    frame_id: str
    timestamp_s: float
    color: Any
    depth: Any
    camera_info: Any

    class Config:
        """Represent Config."""
        arbitrary_types_allowed = True
        extra = "forbid"


class PoseDetection(BaseModel):
    """Store an estimated object pose and confidence in a camera frame."""
    object_id: str
    position_m: Tuple[float, float, float]
    orientation_xyzw: Tuple[float, float, float, float]
    confidence: float = Field(ge=0.0, le=1.0)


class RgbdPoseEstimator(Protocol):
    """Define the replaceable interface for RGB-D object-pose estimators."""

    def estimate(self, object_id: str, frame: CameraFrame) -> PoseDetection:
        """Estimate an object's pose from one synchronized RGB-D frame.

        Args:
            object_id: Logical identifier of the object to detect.
            frame: Color, depth, calibration, and timestamp captured together.

        Returns:
            Detected pose and confidence in the frame declared by the estimator.

        Raises:
            LookupError: If the requested object cannot be detected reliably.
        """
        ...


class RgbdStabilizationConfig(BaseModel):
    """Configure temporal median filtering for RGB-D detections."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    samples: int = Field(default=1, ge=1)
    upper_field_samples: int | None = Field(default=None, ge=1)
    upper_field_y_m: float = -0.14
    confirmation_batches: int = Field(default=1, ge=1)
    maximum_batch_shift_m: float = Field(default=0.004, gt=0.0)


class RgbdCameraPerception:
    """Converts a replaceable RGB-D estimator result into an observation."""

    def __init__(
        self, frame_source, estimator: RgbdPoseEstimator,
        config: RgbdStabilizationConfig | None = None, clock=time.time,
    ):
        """Initialize temporally stabilized RGB-D perception.

        Args:
            frame_source: Provider exposing ``capture()`` for synchronized data.
            estimator: Replaceable object-pose estimator.
            config: Optional temporal stabilization settings.
            clock: Timestamp provider retained for deterministic integration.
        """
        self.frame_source = frame_source
        self.estimator = estimator
        self.clock = clock
        self.config = config or RgbdStabilizationConfig()
        self.stabilization_samples = self.config.samples
        self.upper_field_stabilization_samples = self.config.upper_field_samples
        self.upper_field_y_m = self.config.upper_field_y_m
        self._pending_detections = []
        self._pending_batch_positions = []
        self._camera_generation = None

    def observe(self, object_id: str) -> ObjectObservation:
        """Capture and temporally stabilize one object observation.

        Args:
            object_id: Identifier expected from the pose estimator.

        Returns:
            A median-filtered observation in the frame supplied by the camera.

        Raises:
            LookupError: If more stabilization frames are still required.
            ValueError: If the estimator returns a different object identifier.
        """
        frame = self.frame_source.capture()
        generation = (
            frame.camera_info.get("camera_generation")
            if isinstance(frame.camera_info, dict)
            else None
        )
        if generation != self._camera_generation:
            self._pending_detections.clear()
            self._pending_batch_positions.clear()
            self._camera_generation = generation
        detection = self.estimator.estimate(object_id, frame)
        if detection.object_id != object_id:
            raise ValueError("Pose estimator returned the wrong object_id")
        self._pending_detections.append((frame, detection))
        required_samples = self.stabilization_samples
        if (
            self.upper_field_stabilization_samples is not None
            and detection.position_m[1] >= self.upper_field_y_m
        ):
            required_samples = self.upper_field_stabilization_samples
        if len(self._pending_detections) < required_samples:
            raise LookupError(
                "RGB-D stabilization collecting "
                f"{len(self._pending_detections)}/{required_samples} samples"
            )
        samples = self._pending_detections[-required_samples:]
        self._pending_detections.clear()
        latest_frame, latest_detection = samples[-1]
        position = tuple(
            float(median(sample_detection.position_m[axis] for _, sample_detection in samples))
            for axis in range(3)
        )
        self._pending_batch_positions.append(position)
        required_batches = self.config.confirmation_batches
        if len(self._pending_batch_positions) >= 2:
            shift = math.dist(
                self._pending_batch_positions[-2][:2],
                self._pending_batch_positions[-1][:2],
            )
            if shift > self.config.maximum_batch_shift_m:
                self._pending_batch_positions[:] = [position]
                raise LookupError(
                    "RGB-D pose is still stabilizing between batches: "
                    f"shift_m={shift:.6f}"
                )
        if len(self._pending_batch_positions) < required_batches:
            raise LookupError(
                "RGB-D stabilization confirming batch "
                f"{len(self._pending_batch_positions)}/{required_batches}"
            )
        confirmed = self._pending_batch_positions[-required_batches:]
        self._pending_batch_positions.clear()
        position = tuple(
            float(median(sample[axis] for sample in confirmed))
            for axis in range(3)
        )
        return ObjectObservation(
            object_id=latest_detection.object_id,
            position_m=position,
            orientation_xyzw=latest_detection.orientation_xyzw,
            frame_id=latest_frame.frame_id,
            timestamp_s=latest_frame.timestamp_s,
            confidence=min(sample_detection.confidence for _, sample_detection in samples),
            source=(
                f"rgbd_pose_estimator_median_{required_samples}"
                f"x{required_batches}_stable_batches"
            ),
        )
