"""Factories for calibrated chromatic RGB-D object perception."""

from pathlib import Path
from typing import Any

from pydantic import BaseModel, ConfigDict, Field

from pick_place.core.camera_perception import RgbdCameraPerception, RgbdStabilizationConfig
from pick_place.isaac.usd_perception import CalibratedPerception
from pick_place.isaac.rgbd import (
    ChromaticCubeEstimatorConfig, ChromaticCubeRgbdPoseEstimator, IsaacCameraFrameSource,
)


class PerceptionConfig(BaseModel):
    """Immutable RGB-D segmentation and stabilization settings."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    target_rgb: tuple[float, float, float]
    minimum_pixels: int = Field(gt=0)
    minimum_color_similarity: float
    minimum_saturation: float
    minimum_green_blue_ratio: float
    xy_calibration_m: Any
    world_xy_scale: Any
    world_xy_offset: Any
    world_xy_affine: Any
    world_xy_residual_affine: Any
    world_xy_residual_knots: Any
    residual_neighbour_count: int = Field(gt=0)
    residual_maximum_support_distance_m: float = Field(gt=0.0)
    maximum_association_distance_m: float = Field(gt=0.0)
    detection_roi_half_width_m: float = Field(gt=0.0)
    stabilization_samples: int = Field(gt=0)
    upper_field_stabilization_samples: int = Field(gt=0)
    upper_field_y_m: float
    confirmation_batches: int = Field(default=2, ge=1)
    maximum_batch_shift_m: float = Field(default=0.004, gt=0.0)


class PerceptionAdapter:
    """Adapt a sensor that does not consume a USD prim-path argument."""

    def __init__(self, sensor: Any) -> None:
        """Initialize the prim-path-compatible adapter.

        Args:
            sensor: RGB-D perception object exposing ``observe(object_id)``.
        """
        self.perception = sensor

    def observe(self, object_id: str, _prim_path: str | None = None) -> Any:
        """Request an object observation while accepting an unused prim path.

        Args:
            object_id: Logical identifier forwarded to the RGB-D sensor.
            _prim_path: Compatibility argument ignored by rendered perception.

        Returns:
            Sensor-produced object pose observation.
        """
        return self.perception.observe(object_id)


class PerceptionFactory:
    """Build calibrated RGB-D perception around an initialized camera."""

    def __init__(self, config: PerceptionConfig) -> None:
        """Initialize the factory with immutable calibrated settings.

        Args:
            config: Validated segmentation, stabilization, and calibration data.
        """
        self.config = config

    def create(
        self,
        camera: Any,
        calibration: Any,
        expected_xy_m: tuple[float, float],
        diagnostics_path: Path | None = None,
    ) -> Any:
        """Create a calibrated perception pipeline.

        Args:
            camera: Initialized Isaac camera.
            calibration: World-to-robot rigid transform.
            expected_xy_m: Expected object XY in metres.
            diagnostics_path: Optional run-specific estimator evidence path.

        Returns:
            Calibrated RGB-D perception pipeline.
        """
        half_width = self.config.detection_roi_half_width_m
        estimator = ChromaticCubeRgbdPoseEstimator(
            camera,
            ChromaticCubeEstimatorConfig(
                minimum_pixels=self.config.minimum_pixels,
                xy_calibration_m=self.config.xy_calibration_m,
                target_rgb=self.config.target_rgb,
                minimum_color_similarity=self.config.minimum_color_similarity,
                minimum_saturation=self.config.minimum_saturation,
                world_xy_scale=self.config.world_xy_scale,
                world_xy_offset=self.config.world_xy_offset,
                world_xy_affine=self.config.world_xy_affine,
                world_xy_residual_affine=self.config.world_xy_residual_affine,
                world_xy_residual_knots=self.config.world_xy_residual_knots,
                residual_neighbour_count=self.config.residual_neighbour_count,
                residual_maximum_support_distance_m=self.config.residual_maximum_support_distance_m,
                expected_xy_m=expected_xy_m,
                maximum_association_distance_m=self.config.maximum_association_distance_m,
                detection_workspace_x_m=(expected_xy_m[0] - half_width, expected_xy_m[0] + half_width),
                detection_workspace_y_m=(expected_xy_m[1] - half_width, expected_xy_m[1] + half_width),
                minimum_green_blue_ratio=self.config.minimum_green_blue_ratio,
            ),
        )
        estimator.diagnostics_path = diagnostics_path
        if diagnostics_path is not None:
            estimator.failure_capture_path = diagnostics_path.with_suffix(".png")
        sensor = RgbdCameraPerception(
            IsaacCameraFrameSource(camera, frame_id="world"),
            estimator,
            RgbdStabilizationConfig(
                samples=self.config.stabilization_samples,
                upper_field_samples=self.config.upper_field_stabilization_samples,
                upper_field_y_m=self.config.upper_field_y_m,
                confirmation_batches=self.config.confirmation_batches,
                maximum_batch_shift_m=self.config.maximum_batch_shift_m,
            ),
        )
        return CalibratedPerception(PerceptionAdapter(sensor), calibration=calibration)

    def retarget(self, perception: Any, expected_xy_m: tuple[float, float]) -> None:
        """Clear temporal evidence and retarget detection around an expected XY.

        Args:
            perception: Existing calibrated perception pipeline.
            expected_xy_m: New expected world-frame object XY in metres.

        Side Effects:
            Clears pending detection batches and updates estimator association
            and workspace bounds, preventing stale frames from crossing runs.
        """
        sensor = perception.sensor.perception
        sensor._pending_detections.clear()
        sensor._pending_batch_positions.clear()
        half_width = self.config.detection_roi_half_width_m
        sensor.estimator.expected_xy_m = expected_xy_m
        sensor.estimator.maximum_association_distance_m = half_width
        sensor.estimator.detection_workspace_x_m = (
            expected_xy_m[0] - half_width,
            expected_xy_m[0] + half_width,
        )
        sensor.estimator.detection_workspace_y_m = (
            expected_xy_m[1] - half_width,
            expected_xy_m[1] + half_width,
        )
