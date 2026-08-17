"""Rendered Isaac RGB-D source and color/depth cube pose estimator."""

import time

from .camera_perception import CameraFrame, PoseDetection


class IsaacCameraFrameSource:
    def __init__(self, camera, frame_id="world"):
        self.camera = camera
        self.frame_id = frame_id

    def capture(self):
        import numpy as np

        color = self.camera.get_rgb(device="cpu")
        depth = self.camera.get_depth(device="cpu")
        if color is None or depth is None:
            raise RuntimeError("Isaac camera has not produced valid RGB-D data yet")
        return CameraFrame(
            frame_id=self.frame_id,
            timestamp_s=time.time(),
            color=np.asarray(color),
            depth=np.asarray(depth),
            camera_info={"resolution": self.camera.get_resolution()},
        )


class ChromaticCubeRgbdPoseEstimator:
    """Segments a configured chromatic object and back-projects its depth pixels."""

    def __init__(
        self, camera, minimum_pixels=10, cube_size_m=0.035, depth_cluster_width_m=0.06,
        xy_calibration_m=(0.0, 0.0355), target_rgb=(0.05, 0.20, 0.95),
        minimum_color_similarity=0.90, minimum_saturation=0.25,
        world_xy_scale=(1.0, 1.0), world_xy_offset=(0.0, 0.0),
        world_xy_affine=((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        detection_workspace_x_m=(0.25, 0.45), detection_workspace_y_m=(-0.30, -0.04),
    ):
        self.camera = camera
        self.minimum_pixels = int(minimum_pixels)
        self.cube_size_m = float(cube_size_m)
        self.depth_cluster_width_m = float(depth_cluster_width_m)
        self.xy_calibration_m = tuple(float(value) for value in xy_calibration_m)
        self.target_rgb = tuple(float(value) for value in target_rgb)
        self.minimum_color_similarity = float(minimum_color_similarity)
        self.minimum_saturation = float(minimum_saturation)
        self.world_xy_scale = tuple(float(value) for value in world_xy_scale)
        self.world_xy_offset = tuple(float(value) for value in world_xy_offset)
        self.world_xy_affine = tuple(tuple(float(value) for value in row) for row in world_xy_affine)
        self.detection_workspace_x_m = tuple(float(value) for value in detection_workspace_x_m)
        self.detection_workspace_y_m = tuple(float(value) for value in detection_workspace_y_m)
        self.target_is_chromatic = (
            max(self.target_rgb) - min(self.target_rgb) >= self.minimum_saturation
        )

    def estimate(self, object_id, frame):
        import numpy as np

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
        rows, columns = np.nonzero(mask)
        if len(rows) < self.minimum_pixels:
            raise LookupError(f"Blue cube segmentation found only {len(rows)} valid pixels")
        # Project all chromatic candidates before choosing a cluster.  Selecting
        # the nearest blue surface can confuse YuMi's elevated blue fingertips
        # with the cube when a wider camera lens includes both.  The cube must
        # intersect the known table-height band; this is geometric filtering,
        # not a ground-truth object transform.
        stride = max(1, len(rows) // 500)
        rows, columns = rows[::stride], columns[::stride]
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
        in_workspace = (
            (intersections[:, 0] >= self.detection_workspace_x_m[0])
            & (intersections[:, 0] <= self.detection_workspace_x_m[1])
            & (intersections[:, 1] >= self.detection_workspace_y_m[0])
            & (intersections[:, 1] <= self.detection_workspace_y_m[1])
        )
        intersections = intersections[in_workspace]
        if len(intersections) < self.minimum_pixels:
            raise LookupError(
                f"Workspace-filtered cube segmentation found only {len(intersections)} valid pixels"
            )
        position = np.median(intersections, axis=0)
        position[2] = half
        # Pixels have already passed color, cube-height, ray-plane, and world
        # workspace checks.  Twenty coherent pixels are sufficient evidence at
        # the wide-FOV boundary; requiring 90+ incorrectly rejected accurate
        # edge observations solely because the cube occupies fewer pixels.
        confidence = min(0.999, len(intersections) / float(max(self.minimum_pixels, 1)))
        return PoseDetection(
            object_id=object_id,
            position_m=tuple(float(value) for value in position),
            orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
            confidence=confidence,
        )


class BlueCubeRgbdPoseEstimator(ChromaticCubeRgbdPoseEstimator):
    """Backward-compatible blue-object configuration."""
