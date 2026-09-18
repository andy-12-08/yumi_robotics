"""Rendered Isaac RGB-D source and color/depth cube pose estimator."""

import json
import time
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image
from pydantic import BaseModel, ConfigDict, Field

from pick_place.core.camera_perception import CameraFrame, PoseDetection
from pick_place.isaac.render_freshness import rendering_sequence


class IsaacCameraFrameSource:
    """Capture rendered Isaac RGB-D arrays in a named coordinate frame."""
    def __init__(self, camera, frame_id="world"):
        """Bind an initialized Isaac camera to an observation frame.

        Args:
            camera: Isaac camera providing RGB, depth, and render metadata.
            frame_id: Coordinate-frame identifier assigned to captured data.
        """
        self.camera = camera
        self.frame_id = frame_id

    def capture(self):
        """Return the latest rendered color and metric-depth frame.

        Raises:
            RuntimeError: If Isaac has not produced both render channels.
        """
        current_frame = self.camera.get_current_frame()
        render_frame = rendering_sequence(current_frame)
        minimum_render_frame = getattr(
            self.camera, "_yumi_minimum_render_frame", None
        )
        if minimum_render_frame is not None:
            try:
                is_fresh = render_frame > minimum_render_frame
            except TypeError:
                is_fresh = False
            if not is_fresh:
                raise RuntimeError(
                    "Isaac camera frame predates the latest camera reposition: "
                    f"current={render_frame!r}, required_after={minimum_render_frame!r}"
                )
        color = self.camera.get_rgb(device="cpu")
        depth = self.camera.get_depth(device="cpu")
        if color is None or depth is None:
            raise RuntimeError("Isaac camera has not produced valid RGB-D data yet")
        return CameraFrame(
            frame_id=self.frame_id,
            timestamp_s=time.time(),
            color=np.asarray(color),
            depth=np.asarray(depth),
            camera_info={
                "resolution": self.camera.get_resolution(),
                "rendering_frame": (
                    float(render_frame) if render_frame is not None else None
                ),
                "camera_generation": getattr(
                    self.camera, "_yumi_camera_generation", 0
                ),
            },
        )


class ChromaticCubeEstimatorConfig(BaseModel):
    """Configure chromatic segmentation and world-frame XY calibration."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    minimum_pixels: int = Field(default=10, ge=1)
    cube_size_m: float = Field(default=0.035, gt=0.0)
    xy_calibration_m: tuple[float, float] = (0.0, 0.0)
    target_rgb: tuple[float, float, float] = (0.0, 0.0, 1.0)
    minimum_color_similarity: float = Field(default=0.90, ge=0.0, le=1.0)
    minimum_saturation: float = Field(default=0.25, ge=0.0, le=1.0)
    world_xy_scale: tuple[float, float] = (1.0, 1.0)
    world_xy_offset: tuple[float, float] = (0.0, 0.0)
    world_xy_affine: Any = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    world_xy_residual_affine: Any = None
    residual_full_below_y_m: float = -0.16
    residual_zero_above_y_m: float = -0.14
    expected_xy_m: tuple[float, float] | None = None
    maximum_association_distance_m: float = Field(default=0.012, gt=0.0)
    detection_workspace_x_m: tuple[float, float] = (0.25, 0.45)
    detection_workspace_y_m: tuple[float, float] = (-0.30, -0.04)
    minimum_green_blue_ratio: float | None = Field(default=None, ge=0.0)
    world_xy_residual_knots: Any = None
    residual_neighbour_count: int = Field(default=4, ge=1)
    residual_maximum_support_distance_m: float = Field(default=0.015, gt=0.0)


class ChromaticCubeRgbdPoseEstimator:
    """Segments a configured chromatic object and back-projects its depth pixels."""

    def __init__(self, camera: Any, config: ChromaticCubeEstimatorConfig | None = None):
        """Create a chromatic cube estimator for an initialized camera.

        Args:
            camera: Isaac camera used for ray back-projection.
            config: Segmentation, workspace, and calibration parameters.
                Defaults to :class:`ChromaticCubeEstimatorConfig`.
        """
        config = config or ChromaticCubeEstimatorConfig()
        self.camera = camera
        self.minimum_pixels = config.minimum_pixels
        self.cube_size_m = config.cube_size_m
        self.xy_calibration_m = config.xy_calibration_m
        self.target_rgb = config.target_rgb
        self.minimum_color_similarity = config.minimum_color_similarity
        self.minimum_saturation = config.minimum_saturation
        self.world_xy_scale = config.world_xy_scale
        self.world_xy_offset = config.world_xy_offset
        self.world_xy_affine = config.world_xy_affine
        self.world_xy_residual_affine = (
            None if config.world_xy_residual_affine is None else config.world_xy_residual_affine
        )
        self.residual_full_below_y_m = config.residual_full_below_y_m
        self.residual_zero_above_y_m = config.residual_zero_above_y_m
        self.expected_xy_m = config.expected_xy_m
        self.maximum_association_distance_m = config.maximum_association_distance_m
        self.detection_workspace_x_m = config.detection_workspace_x_m
        self.detection_workspace_y_m = config.detection_workspace_y_m
        self.minimum_green_blue_ratio = config.minimum_green_blue_ratio
        self.world_xy_residual_knots = list(config.world_xy_residual_knots or [])
        self.residual_neighbour_count = config.residual_neighbour_count
        self.residual_maximum_support_distance_m = config.residual_maximum_support_distance_m
        self.target_is_chromatic = (
            max(self.target_rgb) - min(self.target_rgb) >= self.minimum_saturation
        )
        self.failure_capture_path = None
        self.diagnostics_path = None
        self._last_rgb = None
        self._last_chromatic_pixel_count = 0

    def _capture_segmentation_failure(self, rgb, valid_pixels):
        """Persist optional RGB and camera metadata for failed segmentation.

        Args:
            rgb: Most recent normalized or byte-valued color image.
            valid_pixels: Number of pixels accepted by the color mask.

        Side Effects:
            Writes diagnostic image and JSON files when a capture path is set.
            Diagnostic failures are intentionally suppressed so perception
            classification cannot be changed by logging.
        """
        if self.failure_capture_path is None:
            return
        try:
            path = Path(self.failure_capture_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            image = np.clip(np.asarray(rgb)[..., :3] * 255.0, 0, 255).astype(np.uint8)
            Image.fromarray(image, mode="RGB").save(path)
            camera_position, camera_orientation = self.camera.get_world_pose()
            path.with_suffix(".json").write_text(json.dumps({
                "timestamp_s": time.time(),
                "valid_chromatic_pixels": int(valid_pixels),
                "expected_xy_m": self.expected_xy_m,
                "camera_position_m": [float(value) for value in camera_position],
                "camera_orientation_wxyz": [float(value) for value in camera_orientation],
            }, indent=2), encoding="utf-8")
        except Exception:
            # Diagnostics must never alter experiment classification.
            pass

    def _segment_chromatic_pixels(self, frame: CameraFrame) -> tuple[Any, Any, Any]:
        """Segment pixels matching the configured chromatic cube appearance.

        Args:
            frame: Synchronized color and metric-depth camera observation.

        Returns:
            Normalized RGB, depth, and boolean chromatic/depth mask.

        Raises:
            LookupError: If color contrast is unsuitable or too few pixels pass.
        """
        if not self.target_is_chromatic:
            raise LookupError("Configured target lacks sufficient chromatic contrast")
        rgb = np.asarray(frame.color, dtype=float)
        if rgb.max(initial=0.0) > 1.5:
            rgb = rgb / 255.0
        depth = np.asarray(frame.depth, dtype=float).squeeze()
        rgb = np.clip(rgb[..., :3], 0.0, 1.0)
        norms = np.linalg.norm(rgb, axis=-1)
        target = np.asarray(self.target_rgb, dtype=float)
        target /= max(float(np.linalg.norm(target)), 1e-9)
        similarity = np.sum(rgb * target, axis=-1) / np.maximum(norms, 1e-9)
        saturation = np.max(rgb, axis=-1) - np.min(rgb, axis=-1)
        mask = (
            (similarity >= self.minimum_color_similarity)
            & (saturation >= self.minimum_saturation)
            & (norms > 0.15)
            & np.isfinite(depth)
            & (depth > 0.0)
        )
        if self.minimum_green_blue_ratio is not None:
            green_blue_ratio = rgb[..., 1] / np.maximum(rgb[..., 2], 1e-9)
            mask &= green_blue_ratio >= self.minimum_green_blue_ratio
        rows, columns = np.nonzero(mask)
        self._last_rgb = rgb
        self._last_chromatic_pixel_count = len(rows)
        if len(rows) < self.minimum_pixels:
            self._capture_segmentation_failure(rgb, len(rows))
            raise LookupError(f"Blue cube segmentation found only {len(rows)} valid pixels")
        return rgb, depth, mask

    def _project_cube_height_pixels(self, mask: Any, depth: Any) -> tuple[Any, Any]:
        """Project segmented pixels and retain points near cube-center height.

        Args:
            mask: Boolean segmentation mask.
            depth: Metric depth image aligned with the mask.

        Returns:
            Image rows and columns surviving the world-height filter.

        Raises:
            LookupError: If too few pixels occupy the cube-height band.
        """
        rows, _ = np.nonzero(mask)
        sample_step = max(1, int(np.ceil(np.sqrt(len(rows) / 10000.0))))
        sampled_mask = mask[::sample_step, ::sample_step]
        sampled_rows, sampled_columns = np.nonzero(sampled_mask)
        rows = sampled_rows * sample_step
        columns = sampled_columns * sample_step
        pixels = np.column_stack((columns, rows)).astype(float)
        distances = depth[rows, columns]
        points = np.asarray(
            self.camera.get_world_points_from_image_coords(pixels, distances, device="cpu"), dtype=float
        )
        table_band = (
            np.isfinite(points).all(axis=1)
            & (points[:, 2] >= -0.005)
            & (points[:, 2] <= self.cube_size_m + 0.015)
        )
        rows, columns, points = rows[table_band], columns[table_band], points[table_band]
        if len(rows) < self.minimum_pixels:
            raise LookupError(
                f"Cube-height chromatic segmentation found only {len(rows)} valid pixels"
            )
        return rows, columns

    def _intersect_cube_center_plane(self, rows: Any, columns: Any) -> tuple[Any, int]:
        """Intersect sampled camera rays with the horizontal cube-center plane.

        Args:
            rows: Candidate image-row indices.
            columns: Candidate image-column indices.

        Returns:
            World-space plane intersections and the sampled-ray count.

        Raises:
            LookupError: If too few finite rays intersect the plane.
        """
        cube_stride = max(1, len(rows) // 2000)
        rows, columns = rows[::cube_stride], columns[::cube_stride]
        half = self.cube_size_m * 0.5
        camera_position = np.asarray(self.camera.get_world_pose()[0], dtype=float)
        unit_points = np.asarray(
            self.camera.get_world_points_from_image_coords(
                np.column_stack((columns, rows)).astype(float),
                np.ones(len(rows), dtype=float), device="cpu",
            ), dtype=float,
        )
        rays = unit_points - camera_position
        nonparallel = np.abs(rays[:, 2]) >= 1e-8
        rays = rays[nonparallel]
        if len(rays) < self.minimum_pixels:
            raise LookupError("Too few chromatic rays intersect the cube-center plane")
        scales = (half - camera_position[2]) / rays[:, 2]
        intersections = camera_position + scales[:, None] * rays
        return intersections, len(rows)

    def _calibrate_world_xy(self, intersections: Any) -> Any:
        """Apply global and field-dependent calibration to world XY points.

        Args:
            intersections: World-space cube-plane intersections to modify.

        Returns:
            Calibrated intersections after scale, affine, and residual correction.
        """
        intersections[:, 0] += self.xy_calibration_m[0]
        intersections[:, 1] += self.xy_calibration_m[1]
        intersections[:, 0] = self.world_xy_scale[0] * intersections[:, 0] + self.world_xy_offset[0]
        intersections[:, 1] = self.world_xy_scale[1] * intersections[:, 1] + self.world_xy_offset[1]
        calibrated_x = (
            self.world_xy_affine[0][0] * intersections[:, 0]
            + self.world_xy_affine[0][1] * intersections[:, 1]
            + self.world_xy_affine[0][2]
        )
        calibrated_y = (
            self.world_xy_affine[1][0] * intersections[:, 0]
            + self.world_xy_affine[1][1] * intersections[:, 1]
            + self.world_xy_affine[1][2]
        )
        intersections[:, 0] = calibrated_x
        intersections[:, 1] = calibrated_y
        if self.world_xy_residual_affine is not None:
            # The residual calibration is supported by lower-field samples.
            # Blend it out before the upper field to avoid extrapolating into
            # the already validated placement-side camera region.
            original_x = intersections[:, 0].copy()
            original_y = intersections[:, 1].copy()
            residual_x = (
                self.world_xy_residual_affine[0][0] * original_x
                + self.world_xy_residual_affine[0][1] * original_y
                + self.world_xy_residual_affine[0][2]
            )
            residual_y = (
                self.world_xy_residual_affine[1][0] * original_x
                + self.world_xy_residual_affine[1][1] * original_y
                + self.world_xy_residual_affine[1][2]
            )
            span = max(self.residual_zero_above_y_m - self.residual_full_below_y_m, 1e-9)
            alpha = np.clip((self.residual_zero_above_y_m - original_y) / span, 0.0, 1.0)
            intersections[:, 0] = original_x + alpha * (residual_x - original_x)
            intersections[:, 1] = original_y + alpha * (residual_y - original_y)
        return intersections

    def _filter_workspace(self, intersections: Any) -> Any:
        """Retain projected points inside the configured detection workspace.

        Args:
            intersections: Calibrated world-space candidate points.

        Returns:
            Candidate points lying inside configured XY bounds.

        Raises:
            LookupError: If workspace filtering leaves too few points.
        """
        in_workspace = (
            (intersections[:, 0] >= self.detection_workspace_x_m[0])
            & (intersections[:, 0] <= self.detection_workspace_x_m[1])
            & (intersections[:, 1] >= self.detection_workspace_y_m[0])
            & (intersections[:, 1] <= self.detection_workspace_y_m[1])
        )
        intersections = intersections[in_workspace]
        if len(intersections) < self.minimum_pixels:
            if self._last_rgb is not None:
                self._capture_segmentation_failure(
                    self._last_rgb, self._last_chromatic_pixel_count
                )
            raise LookupError(
                f"Workspace-filtered cube segmentation found only {len(intersections)} valid pixels"
            )
        return intersections

    def _apply_spatial_residual(self, position: Any) -> tuple[Any, Any, bool, Any]:
        """Apply locally supported residual calibration to a median estimate.

        Args:
            position: Raw median XYZ cube position.

        Returns:
            Corrected position, original XY, correction flag, and nearest residual
            support distance.
        """
        raw_position_xy = position[:2].copy()
        residual_applied = False
        residual_support_distance_m = None
        if self.world_xy_residual_knots:
            knot_xy = np.asarray(
                [row["observed_xy_m"] for row in self.world_xy_residual_knots], dtype=float
            )
            knot_residual = np.asarray(
                [row["residual_xy_m"] for row in self.world_xy_residual_knots], dtype=float
            )
            distances = np.linalg.norm(knot_xy - raw_position_xy, axis=1)
            count = min(max(self.residual_neighbour_count, 1), len(distances))
            nearest = np.argpartition(distances, count - 1)[:count]
            residual_support_distance_m = float(np.min(distances[nearest]))
            if residual_support_distance_m <= self.residual_maximum_support_distance_m:
                weights = 1.0 / np.maximum(distances[nearest], 1e-6) ** 2
                correction = (
                    np.sum(knot_residual[nearest] * weights[:, None], axis=0)
                    / np.sum(weights)
                )
                position[:2] += correction
                residual_applied = True
        return position, raw_position_xy, residual_applied, residual_support_distance_m

    def _record_diagnostics(
        self, mask: Any, cube_height_pixel_count: int, intersections: Any,
        position: Any, raw_position_xy: Any, residual_applied: bool,
        residual_support_distance_m: Any,
    ) -> None:
        """Persist compact rendered-geometry evidence for field diagnostics.

        Args:
            mask: Final chromatic segmentation mask.
            cube_height_pixel_count: Pixels surviving height filtering.
            intersections: Accepted calibrated world points.
            position: Final corrected XYZ estimate.
            raw_position_xy: XY estimate before residual correction.
            residual_applied: Whether a residual correction was applied.
            residual_support_distance_m: Distance to nearest supporting knot.

        Side Effects:
            Updates last_diagnostics and best-effort writes diagnostic JSON.
        """
        quantiles = np.quantile(intersections[:, :2], [0.02, 0.25, 0.50, 0.75, 0.98], axis=0)
        diagnostics = {
            "timestamp_s": time.time(),
            "chromatic_pixel_count": int(np.count_nonzero(mask)),
            "cube_height_pixel_count": int(cube_height_pixel_count),
            "workspace_point_count": int(len(intersections)),
            "xy_quantiles_m": [[float(v) for v in row] for row in quantiles],
            "xy_trimmed_bounds_center_m": [
                float((quantiles[0, axis] + quantiles[-1, axis]) * 0.5) for axis in range(2)
            ],
            "xy_median_m": [float(position[0]), float(position[1])],
            "xy_raw_median_m": [float(raw_position_xy[0]), float(raw_position_xy[1])],
            "spatial_residual_applied": residual_applied,
            "spatial_residual_support_distance_m": residual_support_distance_m,
        }
        self.last_diagnostics = diagnostics
        try:
            path = (
                Path(self.diagnostics_path)
                if self.diagnostics_path is not None
                else Path(__file__).resolve().parents[3]
                / ".runtime"
                / "rgbd_estimator_diagnostics.json"
            )
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(diagnostics, indent=2), encoding="utf-8")
        except OSError:
            pass

    def _validate_expected_association(self, position: Any) -> None:
        """Reject a cube estimate too far from its expected scene location.

        Args:
            position: Estimated world XYZ cube position.

        Raises:
            LookupError: If planar association error exceeds its configured limit.
        """
        if self.expected_xy_m is not None:
            corrected_association_distance = float(np.linalg.norm(
                position[:2] - np.asarray(self.expected_xy_m, dtype=float)
            ))
            if corrected_association_distance > self.maximum_association_distance_m:
                raise LookupError(
                    "No calibrated cube component is associated with the expected spawn region: "
                    f"distance_m={corrected_association_distance}"
                )

    def estimate(self, object_id: str, frame: CameraFrame) -> PoseDetection:
        """Estimate a cube pose from chromatic and geometric RGB-D evidence.

        Args:
            object_id: Identifier copied into the returned detection.
            frame: Synchronized color and metric-depth observation.

        Returns:
            World-frame pose detection with confidence.

        Raises:
            LookupError: If segmentation, geometry, workspace filtering, or
                expected-position association is unreliable.
        """
        _, depth, mask = self._segment_chromatic_pixels(frame)
        rows, columns = self._project_cube_height_pixels(mask, depth)
        intersections, cube_height_pixel_count = self._intersect_cube_center_plane(rows, columns)
        intersections = self._filter_workspace(self._calibrate_world_xy(intersections))
        position = np.median(intersections, axis=0)
        xy_bounds = np.quantile(intersections[:, :2], [0.02, 0.98], axis=0)
        position[:2] = (xy_bounds[0] + xy_bounds[1]) * 0.5
        position, raw_xy, residual_applied, support_distance = self._apply_spatial_residual(position)
        self._record_diagnostics(
            mask, cube_height_pixel_count, intersections, position, raw_xy,
            residual_applied, support_distance,
        )
        self._validate_expected_association(position)
        half = self.cube_size_m * 0.5
        position[2] = half
        confidence = min(0.999, len(intersections) / float(max(self.minimum_pixels, 1)))
        return PoseDetection(
            object_id=object_id,
            position_m=tuple(float(value) for value in position),
            orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
            confidence=confidence,
        )
