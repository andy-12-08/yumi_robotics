"""Compare RGB-D point-cloud and ray projections for the live camera."""

import asyncio
import builtins
import json
from pathlib import Path

import numpy as np
import omni.kit.app


ROOT = Path(__file__).resolve().parents[1]


async def audit():
    for _ in range(8):
        await omni.kit.app.get_app().next_update_async()
    controller = builtins._yumi_final_autonomous_pick_place
    camera = controller.camera
    rgb = np.asarray(camera.get_rgb(device="cpu"), dtype=float)
    depth = np.asarray(camera.get_depth(device="cpu"), dtype=float).squeeze()
    if rgb.max(initial=0.0) > 1.5:
        rgb /= 255.0
    rgb = np.clip(rgb[..., :3], 0.0, 1.0)
    target = np.asarray(controller.experiment_config.cube_color_rgb, dtype=float)
    target /= np.linalg.norm(target)
    norms = np.linalg.norm(rgb, axis=-1)
    similarity = np.sum(rgb * target, axis=-1) / np.maximum(norms, 1e-9)
    saturation = np.max(rgb, axis=-1) - np.min(rgb, axis=-1)
    mask = (similarity >= 0.90) & (saturation >= 0.25) & np.isfinite(depth) & (depth > 0.0)
    rows, columns = np.nonzero(mask)
    pixels = np.column_stack((columns, rows)).astype(float)
    distances = depth[rows, columns]
    points = np.asarray(camera.get_world_points_from_image_coords(pixels, distances, device="cpu"), dtype=float)
    payload = {
        "pixel_count": len(rows),
        "median_pixel": [float(np.median(columns)), float(np.median(rows))],
        "median_depth_m": float(np.median(distances)),
        "point_cloud_median_world_m": [float(v) for v in np.median(points, axis=0)],
        "point_cloud_mean_world_m": [float(v) for v in np.mean(points, axis=0)],
        "camera_position_m": [float(v) for v in camera.get_world_pose()[0]],
        "actual_cube_center_debug_m": [float(v) for v in controller.initial_cube_xy] + [0.0175],
    }
    (ROOT / "rgbd_projection_audit.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")


builtins._yumi_rgbd_projection_audit_task = asyncio.ensure_future(audit())
