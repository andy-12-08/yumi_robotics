"""Capture real RGB-D perception artifacts from the live Isaac Sim stage."""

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
from pick_place.controller import create_controller
from pick_place.isaac.rgbd import IsaacCameraFrameSource
from pick_place.workspace import select_arm_for_cube_xy_m


OUTPUT_DIR = PROJECT_ROOT / ".runtime" / "perception_capture"
CUBE_PATH = "/World/Hold_Test_Cube_35mm"


def _cube_position(stage):
    prim = stage.GetPrimAtPath(CUBE_PATH)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Cube prim is missing: {CUBE_PATH}")
    value = UsdGeom.XformCache().GetLocalToWorldTransform(prim).ExtractTranslation()
    return tuple(float(value[index]) for index in range(3))


def _save_rgb(path, color):
    rgb = np.asarray(color)
    if np.issubdtype(rgb.dtype, np.floating):
        rgb = np.clip(rgb, 0.0, 1.0) * 255.0
    Image.fromarray(np.asarray(rgb[..., :3], dtype=np.uint8), "RGB").save(path)


def _save_depth(path, depth):
    values = np.asarray(depth, dtype=float).squeeze()
    valid = np.isfinite(values) & (values > 0.0)
    if not np.any(valid):
        raise RuntimeError("Depth frame contains no valid values")
    low, high = np.quantile(values[valid], [0.02, 0.98])
    span = max(float(high - low), 1e-9)
    normalized = np.clip((values - low) / span, 0.0, 1.0)
    # Compact blue -> cyan -> yellow -> red visualization made only from the
    # measured metric depth. Near pixels are warm; far pixels are cool.
    near = 1.0 - normalized
    red = np.clip(1.5 * near, 0.0, 1.0)
    green = np.clip(1.5 - np.abs(2.0 * near - 1.0) * 1.5, 0.0, 1.0)
    blue = np.clip(1.5 * normalized, 0.0, 1.0)
    image = np.stack((red, green, blue), axis=-1)
    image[~valid] = 0.0
    Image.fromarray(np.asarray(image * 255.0, dtype=np.uint8), "RGB").save(path)
    return float(np.min(values[valid])), float(np.max(values[valid]))


def _save_mask(path, mask):
    Image.fromarray(np.asarray(mask, dtype=np.uint8) * 255, "L").save(path)


def _save_point_cloud(path, points, center):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure = plt.figure(figsize=(8, 6), dpi=180)
    axis = figure.add_subplot(111, projection="3d")
    stride = max(1, len(points) // 12000)
    shown = points[::stride]
    axis.scatter(shown[:, 0], shown[:, 1], shown[:, 2], s=2, c="#00bfe8", alpha=0.75)
    axis.scatter([center[0]], [center[1]], [center[2]], s=70, c="#ef233c", marker="x", linewidths=2)
    axis.set_xlabel("X (m)")
    axis.set_ylabel("Y (m)")
    axis.set_zlabel("Z (m)")
    axis.set_title("Segmented RGB-D pixels back-projected to world coordinates")
    axis.view_init(elev=28, azim=-55)
    figure.tight_layout()
    figure.savefig(path, facecolor="white", bbox_inches="tight")
    plt.close(figure)


def _save_position(path, points, position):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axis = plt.subplots(figsize=(7, 6), dpi=180)
    stride = max(1, len(points) // 12000)
    shown = points[::stride]
    axis.scatter(shown[:, 0], shown[:, 1], s=3, c="#00bfe8", alpha=0.55, label="Projected object points")
    axis.scatter([position[0]], [position[1]], s=110, c="#ef233c", marker="x", linewidths=3, label="Estimated center")
    axis.annotate(
        f"({position[0]:.4f}, {position[1]:.4f}, {position[2]:.4f}) m",
        xy=(position[0], position[1]), xytext=(14, 14), textcoords="offset points",
        arrowprops={"arrowstyle": "->", "color": "#23395d"}, color="#23395d",
    )
    axis.set_xlabel("World X (m)")
    axis.set_ylabel("World Y (m)")
    axis.set_title("Estimated cube position")
    axis.set_aspect("equal", adjustable="datalim")
    axis.grid(True, alpha=0.25)
    axis.legend(loc="best")
    figure.tight_layout()
    figure.savefig(path, facecolor="white", bbox_inches="tight")
    plt.close(figure)


async def capture():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No USD stage is open")

    cube_xyz = _cube_position(stage)
    arm, selection = select_arm_for_cube_xy_m(cube_xyz[:2])
    _, controller, _ = create_controller(arm, cube_xyz[:2], run_id="perception-capture")
    controller.robot_controller.set_park_pose(update_state=True)
    controller.inactive_robot_controller.set_park_pose(update_state=True)

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    app = omni.kit.app.get_app()
    for _ in range(60):
        await app.next_update_async()

    rgbd = controller.perception.perception.sensor.perception
    estimator = rgbd.estimator
    frame_source = IsaacCameraFrameSource(controller.camera, frame_id="world")
    frame = frame_source.capture()
    _, depth, mask = estimator._segment_chromatic_pixels(frame)

    rows, columns = np.nonzero(mask)
    pixels = np.column_stack((columns, rows)).astype(float)
    distances = depth[rows, columns]
    back_projected = np.asarray(
        controller.camera.get_world_points_from_image_coords(pixels, distances, device="cpu"),
        dtype=float,
    )
    valid = np.isfinite(back_projected).all(axis=1)
    back_projected = back_projected[valid]

    # Run the exact estimator on this frame for its geometric evidence, then
    # run the production multi-frame observer until it returns a stable result.
    single_detection = estimator.estimate("blue_cube", frame)
    stable_observation = None
    last_error = None
    for _ in range(160):
        await app.next_update_async()
        try:
            stable_observation = controller.perception.observe("blue_cube", CUBE_PATH)
            break
        except LookupError as exc:
            last_error = str(exc)
    if stable_observation is None:
        raise RuntimeError(f"Perception did not stabilize: {last_error}")

    rgb_path = OUTPUT_DIR / "01_actual_rgb.png"
    depth_path = OUTPUT_DIR / "02_actual_depth.png"
    mask_path = OUTPUT_DIR / "03_actual_segmentation_mask.png"
    points_path = OUTPUT_DIR / "04_actual_back_projected_points.png"
    position_path = OUTPUT_DIR / "05_actual_position_estimate.png"
    raw_depth_path = OUTPUT_DIR / "actual_depth_m.npy"
    raw_points_path = OUTPUT_DIR / "actual_back_projected_points_m.npy"
    metadata_path = OUTPUT_DIR / "capture_metadata.json"

    _save_rgb(rgb_path, frame.color)
    depth_range = _save_depth(depth_path, frame.depth)
    _save_mask(mask_path, mask)
    np.save(raw_depth_path, np.asarray(frame.depth, dtype=np.float32))
    np.save(raw_points_path, np.asarray(back_projected, dtype=np.float32))
    _save_point_cloud(points_path, back_projected, stable_observation.position_m)
    _save_position(position_path, back_projected, stable_observation.position_m)

    metadata = {
        "stage": stage.GetRootLayer().identifier,
        "cube_usd_position_m": list(cube_xyz),
        "selected_arm": arm,
        "selection": selection,
        "camera_position_m": list(controller.camera_position),
        "camera_look_at_m": list(controller.camera_look_at),
        "rgb_shape": list(np.asarray(frame.color).shape),
        "depth_shape": list(np.asarray(frame.depth).shape),
        "depth_range_m": list(depth_range),
        "segmented_pixel_count": int(np.count_nonzero(mask)),
        "back_projected_point_count": int(len(back_projected)),
        "single_frame_position_m": list(single_detection.position_m),
        "stable_position_m": list(stable_observation.position_m),
        "stable_confidence": float(stable_observation.confidence),
        "stable_source": stable_observation.source,
        "files": [str(path) for path in (rgb_path, depth_path, mask_path, points_path, position_path)],
    }
    metadata_path.write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    return metadata


async def _run_and_publish():
    result_path = OUTPUT_DIR / "capture_result.json"
    try:
        result = await capture()
        payload = {"ok": True, "result": result}
    except Exception as exc:
        payload = {"ok": False, "error": repr(exc)}
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    result_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


task = asyncio.ensure_future(_run_and_publish())
CONNECTOR_RESULT = {
    "submission": {
        "message": "Real perception capture scheduled",
        "result_path": str(OUTPUT_DIR / "capture_result.json"),
    }
}
