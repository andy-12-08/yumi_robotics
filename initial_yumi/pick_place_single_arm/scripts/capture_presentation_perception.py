"""Create a presentation figure from one real overview RGB-D camera frame."""

import asyncio
import json
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
from PIL import Image
from pxr import UsdGeom

from pick_place.configuration import PROJECT_ROOT
from pick_place.isaac.camera import CameraConfig, RgbdCameraManager
from pick_place.isaac.camera_defaults import (
    RGBD_MINIMUM_COLOR_SIMILARITY,
    RGBD_MINIMUM_GREEN_BLUE_RATIO,
    RGBD_MINIMUM_SATURATION,
    RGBD_TARGET_RGB,
)
from pick_place.isaac.rgbd import (
    ChromaticCubeEstimatorConfig,
    ChromaticCubeRgbdPoseEstimator,
    IsaacCameraFrameSource,
)
from pick_place.runtime_state import RuntimeState


OUTPUT_DIR = PROJECT_ROOT / ".runtime" / "presentation_perception"
CUBE_PATH = "/World/Hold_Test_Cube_35mm"
CAMERA_POSITION_M = (1.60, -1.60, 1.25)
CAMERA_LOOK_AT_M = (0.18, -0.05, 0.20)
CAMERA_RESOLUTION = (1600, 1000)


def _world_position(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Required prim is missing: {prim_path}")
    value = UsdGeom.XformCache().GetLocalToWorldTransform(prim).ExtractTranslation()
    return np.asarray([float(value[index]) for index in range(3)], dtype=float)


def _rgb_u8(color):
    rgb = np.asarray(color)
    if np.issubdtype(rgb.dtype, np.floating):
        rgb = np.clip(rgb, 0.0, 1.0) * 255.0
    return np.asarray(rgb[..., :3], dtype=np.uint8)


def _target_points(camera, mask, depth, expected_xyz):
    rows, columns = np.nonzero(mask)
    pixels = np.column_stack((columns, rows)).astype(float)
    distances = depth[rows, columns]
    points = np.asarray(
        camera.get_world_points_from_image_coords(pixels, distances, device="cpu"),
        dtype=float,
    )
    finite = np.isfinite(points).all(axis=1)
    roi = (
        finite
        & (np.abs(points[:, 0] - expected_xyz[0]) <= 0.040)
        & (np.abs(points[:, 1] - expected_xyz[1]) <= 0.040)
        & (points[:, 2] >= -0.005)
        & (points[:, 2] <= 0.060)
    )
    target_mask = np.zeros_like(mask, dtype=bool)
    target_mask[rows[roi], columns[roi]] = True
    return points[roi], target_mask


def _save_raw_artifacts(rgb, depth, mask, points):
    Image.fromarray(rgb, "RGB").save(OUTPUT_DIR / "01_raw_rgb.png")
    Image.fromarray(mask.astype(np.uint8) * 255, "L").save(
        OUTPUT_DIR / "03_object_mask.png"
    )
    np.save(OUTPUT_DIR / "02_raw_depth_m.npy", depth.astype(np.float32))
    np.save(OUTPUT_DIR / "04_object_points_world_m.npy", points.astype(np.float32))


def _save_depth_png(depth):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    valid = np.isfinite(depth) & (depth > 0.0)
    low, high = np.quantile(depth[valid], [0.01, 0.99])
    figure, axis = plt.subplots(figsize=(12, 7.5), dpi=160)
    image = axis.imshow(depth, cmap="viridis_r", vmin=low, vmax=high)
    axis.set_axis_off()
    colorbar = figure.colorbar(image, ax=axis, fraction=0.035, pad=0.02)
    colorbar.set_label("Distance from camera (m)")
    figure.tight_layout()
    figure.savefig(OUTPUT_DIR / "02_depth_visualization.png", facecolor="white", bbox_inches="tight")
    plt.close(figure)
    return float(np.min(depth[valid])), float(np.max(depth[valid]))


def _set_equal_3d(axis, points):
    center = np.mean(points, axis=0)
    span = max(float(np.ptp(points[:, index])) for index in range(3))
    radius = max(span * 0.62, 0.025)
    axis.set_xlim(center[0] - radius, center[0] + radius)
    axis.set_ylim(center[1] - radius, center[1] + radius)
    axis.set_zlim(max(-0.005, center[2] - radius), center[2] + radius)


def _scatter(axis, points, center=None):
    from matplotlib.ticker import MaxNLocator, FormatStrFormatter

    stride = max(1, len(points) // 9000)
    shown = points[::stride]
    axis.scatter(shown[:, 0], shown[:, 1], shown[:, 2], s=2.2, c="#00bfe8", alpha=0.72)
    if center is not None:
        axis.scatter([center[0]], [center[1]], [center[2]], s=95, c="#ef233c", marker="x", linewidths=3)
        axis.text(center[0], center[1], center[2] + 0.012, "  (X, Y, Z)", color="#172554", fontsize=10)
    axis.set_xlabel("X (m)", fontsize=9, labelpad=2)
    axis.set_ylabel("Y (m)", fontsize=9, labelpad=2)
    axis.set_zlabel("Z (m)", fontsize=9, labelpad=2)
    for coordinate_axis in (axis.xaxis, axis.yaxis, axis.zaxis):
        coordinate_axis.set_major_locator(MaxNLocator(nbins=3))
        coordinate_axis.set_major_formatter(FormatStrFormatter("%.2f"))
    axis.tick_params(axis="x", labelsize=7, pad=0)
    axis.tick_params(axis="y", labelsize=7, pad=0)
    axis.tick_params(axis="z", labelsize=7, pad=0)
    axis.view_init(elev=27, azim=-55)
    _set_equal_3d(axis, points)


def _save_point_figures(points, center):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure = plt.figure(figsize=(8, 7), dpi=170)
    axis = figure.add_subplot(111, projection="3d")
    _scatter(axis, points)
    axis.set_title("Object pixels back-projected to 3D")
    figure.tight_layout()
    figure.savefig(OUTPUT_DIR / "04_back_projected_3d_points.png", facecolor="white", bbox_inches="tight")
    plt.close(figure)

    figure = plt.figure(figsize=(8, 7), dpi=170)
    axis = figure.add_subplot(111, projection="3d")
    _scatter(axis, points, center=center)
    axis.set_title("Estimated object position")
    figure.tight_layout()
    figure.savefig(OUTPUT_DIR / "05_position_estimate.png", facecolor="white", bbox_inches="tight")
    plt.close(figure)


def _save_composite(rgb, depth, mask, points, center):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    valid = np.isfinite(depth) & (depth > 0.0)
    low, high = np.quantile(depth[valid], [0.01, 0.99])
    figure = plt.figure(figsize=(20, 6.7), dpi=160, facecolor="white")
    outer = figure.add_gridspec(1, 4, wspace=0.20)

    first = outer[0].subgridspec(2, 1, hspace=0.08)
    rgb_axis = figure.add_subplot(first[0])
    rgb_axis.imshow(rgb)
    rgb_axis.set_title("RGB", fontsize=12, fontweight="bold")
    rgb_axis.set_axis_off()
    depth_axis = figure.add_subplot(first[1])
    depth_image = depth_axis.imshow(depth, cmap="viridis_r", vmin=low, vmax=high)
    depth_axis.set_title("Depth (metres)", fontsize=12, fontweight="bold")
    depth_axis.set_axis_off()
    figure.colorbar(depth_image, ax=depth_axis, fraction=0.040, pad=0.02)

    mask_axis = figure.add_subplot(outer[1])
    mask_axis.imshow(mask, cmap="gray", vmin=0, vmax=1)
    mask_axis.set_axis_off()

    points_axis = figure.add_subplot(outer[2], projection="3d")
    _scatter(points_axis, points)

    center_axis = figure.add_subplot(outer[3], projection="3d")
    _scatter(center_axis, points, center=center)

    titles = (
        "1  RGB-D CAPTURE",
        "2  SEGMENTATION",
        "3  PIXELS TO 3D",
        "4  POSITION ESTIMATE",
    )
    title_axes = (rgb_axis, mask_axis, points_axis, center_axis)
    for axis, title in zip(title_axes, titles):
        box = axis.get_position()
        figure.text(
            (box.x0 + box.x1) * 0.5, 0.965, title,
            ha="center", va="top", fontsize=15, fontweight="bold", color="#12355b",
        )
    figure.text(
        0.5, 0.018,
        "RGB + Depth  →  Object Mask  →  3D World Points  →  Object Center",
        ha="center", fontsize=15, fontweight="bold", color="#12355b",
    )
    figure.savefig(
        OUTPUT_DIR / "presentation_perception_pipeline.png",
        facecolor="white", bbox_inches="tight", pad_inches=0.18,
    )
    plt.close(figure)


async def capture():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No USD stage is open")
    cube_xyz = _world_position(stage, CUBE_PATH)

    manager = RgbdCameraManager(
        CameraConfig(
            arm_name="presentation",
            prim_path="/World/YumiPresentationRgbdCamera",
            resolution=CAMERA_RESOLUTION,
            frequency_hz=20.0,
            focal_length_mm=2.7,
            up_axis=(0.0, 0.0, 1.0),
            orientation_wxyz=None,
            near_clip_m=0.01,
            far_clip_m=10.0,
        ),
        RuntimeState(),
    )
    camera = manager.acquire(stage, CAMERA_POSITION_M, CAMERA_LOOK_AT_M)
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    app = omni.kit.app.get_app()
    for _ in range(75):
        await app.next_update_async()

    frame = IsaacCameraFrameSource(camera, frame_id="world").capture()
    rgb = _rgb_u8(frame.color)
    depth = np.asarray(frame.depth, dtype=float).squeeze()
    # Persist the unmodified synchronized channels before any perception step
    # so camera framing and visibility can be audited even if segmentation
    # rejects the frame.
    Image.fromarray(rgb, "RGB").save(OUTPUT_DIR / "00_overview_rgb_unprocessed.png")
    np.save(OUTPUT_DIR / "00_overview_depth_m_unprocessed.npy", depth.astype(np.float32))
    estimator = ChromaticCubeRgbdPoseEstimator(
        camera,
        ChromaticCubeEstimatorConfig(
            minimum_pixels=5,
            cube_size_m=0.035,
            target_rgb=RGBD_TARGET_RGB,
            minimum_color_similarity=RGBD_MINIMUM_COLOR_SIMILARITY,
            minimum_saturation=RGBD_MINIMUM_SATURATION,
            minimum_green_blue_ratio=RGBD_MINIMUM_GREEN_BLUE_RATIO,
            expected_xy_m=tuple(cube_xyz[:2]),
            maximum_association_distance_m=0.05,
            detection_workspace_x_m=(cube_xyz[0] - 0.05, cube_xyz[0] + 0.05),
            detection_workspace_y_m=(cube_xyz[1] - 0.05, cube_xyz[1] + 0.05),
        ),
    )
    _, _, chromatic_mask = estimator._segment_chromatic_pixels(frame)
    points, object_mask = _target_points(camera, chromatic_mask, depth, cube_xyz)
    if len(points) < 5:
        raise RuntimeError(f"Overview camera isolated only {len(points)} cube points")
    center = np.median(points, axis=0)

    _save_raw_artifacts(rgb, depth, object_mask, points)
    depth_range = _save_depth_png(depth)
    _save_point_figures(points, center)
    _save_composite(rgb, depth, object_mask, points, center)
    metadata = {
        "stage": stage.GetRootLayer().identifier,
        "camera_position_m": list(CAMERA_POSITION_M),
        "camera_look_at_m": list(CAMERA_LOOK_AT_M),
        "camera_resolution": list(CAMERA_RESOLUTION),
        "cube_usd_position_m": cube_xyz.tolist(),
        "estimated_position_m": center.tolist(),
        "depth_range_m": list(depth_range),
        "object_pixel_count": int(np.count_nonzero(object_mask)),
        "object_point_count": int(len(points)),
        "source": "single synchronized live Isaac Sim overview RGB-D frame",
    }
    (OUTPUT_DIR / "capture_metadata.json").write_text(
        json.dumps(metadata, indent=2), encoding="utf-8"
    )
    return metadata


async def _run_and_publish():
    result_path = OUTPUT_DIR / "capture_result.json"
    try:
        payload = {"ok": True, "result": await capture()}
    except Exception as exc:
        payload = {"ok": False, "error": repr(exc)}
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    result_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


asyncio.ensure_future(_run_and_publish())
CONNECTOR_RESULT = {
    "submission": {
        "message": "Real overview perception capture scheduled",
        "result_path": str(OUTPUT_DIR / "capture_result.json"),
    }
}
