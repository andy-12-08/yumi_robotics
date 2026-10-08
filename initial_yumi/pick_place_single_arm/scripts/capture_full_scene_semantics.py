"""Capture a full-scene semantic perception pipeline from live Isaac Sim."""

import asyncio
import json
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
import omni.replicator.core as rep
from PIL import Image

from pick_place.configuration import PROJECT_ROOT
from pick_place.isaac.camera import CameraConfig, RgbdCameraManager
from pick_place.isaac.rgbd import IsaacCameraFrameSource
from pick_place.runtime_state import RuntimeState


OUTPUT_DIR = PROJECT_ROOT / ".runtime" / "full_scene_semantics"
CAMERA_POSITION_M = (1.60, -1.60, 1.25)
CAMERA_LOOK_AT_M = (0.18, -0.05, 0.20)
CAMERA_RESOLUTION = (1600, 1000)
SEMANTIC_TARGETS = {
    "/yumi": "robot",
    "/World/Hold_Test_Cube_35mm": "cube",
    "/World/Stage4B_Place_Target": "target",
    "/World/Stage4_Place_Target": "target",
    "/World/defaultGroundPlane": "ground",
}
PALETTE = {
    "background": (32, 38, 50),
    "ground": (190, 197, 205),
    "robot": (42, 95, 173),
    "cube": (0, 194, 224),
    "target": (42, 205, 151),
    "unlabeled": (90, 90, 100),
}


def _apply_class_label(prim, label):
    try:
        from isaacsim.core.utils.semantics import add_labels
        add_labels(prim, labels=[label], instance_name="class")
        return
    except Exception:
        pass
    from pxr import Semantics
    api = Semantics.SemanticsAPI.Apply(prim, "class")
    api.CreateSemanticTypeAttr().Set("class")
    api.CreateSemanticDataAttr().Set(label)


def _label_scene(stage):
    applied = {}
    for path, label in SEMANTIC_TARGETS.items():
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            _apply_class_label(prim, label)
            applied[path] = label
    missing = sorted(set(SEMANTIC_TARGETS) - set(applied))
    if missing:
        raise RuntimeError(f"Semantic target prims are missing: {missing}")
    return applied


def _rgb_u8(color):
    rgb = np.asarray(color)
    if np.issubdtype(rgb.dtype, np.floating):
        rgb = np.clip(rgb, 0.0, 1.0) * 255.0
    return np.asarray(rgb[..., :3], dtype=np.uint8)


def _extract_label(value):
    if isinstance(value, dict):
        for key in ("class", "label", "semanticLabel"):
            if key in value and value[key]:
                return str(value[key]).lower()
        for nested in value.values():
            label = _extract_label(nested)
            if label:
                return label
    elif isinstance(value, (list, tuple)):
        for nested in value:
            label = _extract_label(nested)
            if label:
                return label
    elif isinstance(value, str):
        return value.lower()
    return None


def _semantic_classes(annotation, shape):
    data = np.asarray(annotation.get("data"))
    if data.shape[:2] != shape:
        data = data.reshape(shape)
    if data.ndim == 3:
        data = data[..., 0]
    info = annotation.get("info") or {}
    mapping = info.get("idToLabels") or info.get("idToLabel") or {}
    id_to_class = {0: "background"}
    for key, value in mapping.items():
        try:
            semantic_id = int(key)
        except (TypeError, ValueError):
            continue
        id_to_class[semantic_id] = _extract_label(value) or "unlabeled"
    classes = np.full(shape, "background", dtype=object)
    for semantic_id in np.unique(data):
        label = id_to_class.get(int(semantic_id), "unlabeled")
        classes[data == semantic_id] = label
    return data.astype(np.uint32), classes, id_to_class, info


def _colorize_classes(classes):
    output = np.zeros((*classes.shape, 3), dtype=np.uint8)
    for label in np.unique(classes):
        output[classes == label] = PALETTE.get(str(label), PALETTE["unlabeled"])
    return output


def _back_project(camera, depth, classes, step=4):
    rows = np.arange(0, depth.shape[0], step)
    columns = np.arange(0, depth.shape[1], step)
    grid_columns, grid_rows = np.meshgrid(columns, rows)
    flat_rows = grid_rows.ravel()
    flat_columns = grid_columns.ravel()
    distances = depth[flat_rows, flat_columns]
    valid = np.isfinite(distances) & (distances > 0.0)
    pixels = np.column_stack((flat_columns[valid], flat_rows[valid])).astype(float)
    points = np.asarray(
        camera.get_world_points_from_image_coords(pixels, distances[valid], device="cpu"),
        dtype=float,
    )
    labels = classes[flat_rows[valid], flat_columns[valid]]
    finite = np.isfinite(points).all(axis=1)
    return points[finite], labels[finite]


def _cube_center(points, labels):
    selected = points[labels == "cube"]
    if not len(selected):
        raise RuntimeError("Semantic point cloud contains no cube points")
    return np.median(selected, axis=0), int(len(selected))


def _plot_cloud(axis, points, labels, cube_center=None, focus_cube=False):
    # Ground remains visible in semantic segmentation, but is intentionally
    # omitted here so it does not obscure the robot and task objects.
    for label in ("robot", "cube", "target", "unlabeled"):
        selected = points[labels == label]
        if not len(selected):
            continue
        limit = 15000 if label == "ground" else 12000
        stride = max(1, len(selected) // limit)
        color = np.asarray(PALETTE.get(label, PALETTE["unlabeled"])) / 255.0
        axis.scatter(
            selected[::stride, 0], selected[::stride, 1], selected[::stride, 2],
            s=(8.0 if focus_cube and label == "cube" else 2.0),
            c=[color], alpha=0.88 if focus_cube and label == "cube" else 0.78,
            label=label.title(),
        )
    if cube_center is not None:
        center = np.asarray(cube_center, dtype=float)
        label_point = center + np.asarray((0.045, 0.035, 0.065))
        axis.scatter(
            [center[0]], [center[1]], [center[2]],
            s=150, c="#ef233c", marker="x", linewidths=3.5,
        )
        axis.plot(
            [center[0], label_point[0]],
            [center[1], label_point[1]],
            [center[2], label_point[2]],
            color="#ef233c", linewidth=1.8,
        )
        axis.text(
            label_point[0], label_point[1], label_point[2],
            "Cube center", fontsize=9, fontweight="bold", color="#b20d30",
        )
    axis.set_xlabel("X (m)", fontsize=8, labelpad=1)
    axis.set_ylabel("Y (m)", fontsize=8, labelpad=1)
    axis.set_zlabel("Z (m)", fontsize=8, labelpad=1)
    axis.tick_params(labelsize=6, pad=0)
    axis.view_init(elev=24, azim=-55)
    axis.set_xlim(-0.55, 0.75)
    axis.set_ylim(-0.75, 0.55)
    axis.set_zlim(0.0, 1.0)
    if focus_cube and cube_center is not None:
        center = np.asarray(cube_center, dtype=float)
        axis.set_xlim(center[0] - 0.10, center[0] + 0.10)
        axis.set_ylim(center[1] - 0.10, center[1] + 0.10)
        axis.set_zlim(0.0, 0.13)


def _save_outputs(rgb, depth, semantic_color, points, labels, cube_center):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch

    Image.fromarray(rgb, "RGB").save(OUTPUT_DIR / "01_full_scene_rgb.png")
    Image.fromarray(semantic_color, "RGB").save(OUTPUT_DIR / "03_full_scene_semantic_segmentation.png")
    np.save(OUTPUT_DIR / "02_full_scene_depth_m.npy", depth.astype(np.float32))
    np.save(OUTPUT_DIR / "04_full_scene_points_m.npy", points.astype(np.float32))

    valid = np.isfinite(depth) & (depth > 0.0)
    low, high = np.quantile(depth[valid], [0.01, 0.99])
    figure, axis = plt.subplots(figsize=(12, 7.5), dpi=160)
    image = axis.imshow(depth, cmap="viridis_r", vmin=low, vmax=high)
    axis.set_axis_off()
    colorbar = figure.colorbar(image, ax=axis, fraction=0.035, pad=0.02)
    colorbar.set_label("Distance from camera (m)")
    figure.tight_layout()
    figure.savefig(OUTPUT_DIR / "02_full_scene_depth.png", facecolor="white", bbox_inches="tight")
    plt.close(figure)

    figure = plt.figure(figsize=(8, 7), dpi=170)
    axis = figure.add_subplot(111, projection="3d")
    _plot_cloud(axis, points, labels)
    axis.set_title("Full-scene semantic point cloud")
    axis.legend(loc="upper left", fontsize=7)
    figure.tight_layout()
    figure.savefig(OUTPUT_DIR / "04_full_scene_semantic_point_cloud.png", facecolor="white", bbox_inches="tight")
    plt.close(figure)

    figure = plt.figure(figsize=(8, 7), dpi=170)
    axis = figure.add_subplot(111, projection="3d")
    _plot_cloud(axis, points, labels, cube_center=cube_center, focus_cube=True)
    axis.set_title("Cube-position estimate")
    axis.legend(loc="upper left", fontsize=7)
    figure.tight_layout()
    figure.savefig(OUTPUT_DIR / "05_full_scene_position_estimates.png", facecolor="white", bbox_inches="tight")
    plt.close(figure)

    figure = plt.figure(figsize=(20, 6.7), dpi=160, facecolor="white")
    outer = figure.add_gridspec(1, 4, wspace=0.18)
    first = outer[0].subgridspec(2, 1, hspace=0.08)
    rgb_axis = figure.add_subplot(first[0])
    rgb_axis.imshow(rgb)
    rgb_axis.set_title("RGB", fontsize=11, fontweight="bold")
    rgb_axis.set_axis_off()
    depth_axis = figure.add_subplot(first[1])
    depth_image = depth_axis.imshow(depth, cmap="viridis_r", vmin=low, vmax=high)
    depth_axis.set_title("Depth (metres)", fontsize=11, fontweight="bold")
    depth_axis.set_axis_off()
    figure.colorbar(depth_image, ax=depth_axis, fraction=0.04, pad=0.02)

    semantic_axis = figure.add_subplot(outer[1])
    semantic_axis.imshow(semantic_color)
    semantic_axis.set_axis_off()
    legend_labels = [label for label in ("robot", "cube", "target", "ground", "background") if np.any(labels == label) or label == "background"]
    semantic_axis.legend(
        handles=[Patch(color=np.asarray(PALETTE[label]) / 255.0, label=label.title()) for label in legend_labels],
        loc="lower center", bbox_to_anchor=(0.5, -0.12), ncol=3, fontsize=7, frameon=False,
    )

    cloud_axis = figure.add_subplot(outer[2], projection="3d")
    _plot_cloud(cloud_axis, points, labels)
    center_axis = figure.add_subplot(outer[3], projection="3d")
    _plot_cloud(
        center_axis, points, labels,
        cube_center=cube_center, focus_cube=True,
    )

    title_axes = (rgb_axis, semantic_axis, cloud_axis, center_axis)
    titles = ("1  RGB-D CAPTURE", "2  SEMANTIC SEGMENTATION", "3  SEGMENTED 3D SCENE", "4  CUBE POSITION")
    for axis, title in zip(title_axes, titles):
        box = axis.get_position()
        figure.text((box.x0 + box.x1) * 0.5, 0.965, title, ha="center", va="top", fontsize=14, fontweight="bold", color="#12355b")
    figure.text(
        0.5, 0.018,
        "RGB + Depth  →  Pixel Classes  →  Semantic 3D Points  →  Cube Center",
        ha="center", fontsize=14, fontweight="bold", color="#12355b",
    )
    figure.savefig(OUTPUT_DIR / "full_scene_semantic_pipeline.png", facecolor="white", bbox_inches="tight", pad_inches=0.18)
    plt.close(figure)
    return float(np.min(depth[valid])), float(np.max(depth[valid]))


async def capture():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No USD stage is open")
    applied = _label_scene(stage)

    manager = RgbdCameraManager(
        CameraConfig(
            arm_name="full_scene_semantics",
            prim_path="/World/YumiFullSceneSemanticCamera",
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
    render_product = getattr(camera, "_render_product_path", None)
    if not render_product:
        raise RuntimeError("Isaac camera did not expose its render product")
    annotator = rep.AnnotatorRegistry.get_annotator(
        "semantic_segmentation", init_params={"colorize": False}
    )
    annotator.attach([render_product])
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    app = omni.kit.app.get_app()
    for _ in range(90):
        await app.next_update_async()

    frame = IsaacCameraFrameSource(camera, frame_id="world").capture()
    rgb = _rgb_u8(frame.color)
    depth = np.asarray(frame.depth, dtype=float).squeeze()
    annotation = annotator.get_data()
    semantic_ids, classes, id_to_class, semantic_info = _semantic_classes(
        annotation, depth.shape
    )
    semantic_color = _colorize_classes(classes)
    points, point_labels = _back_project(camera, depth, classes, step=4)
    cube_center, cube_center_sample_count = _cube_center(points, point_labels)
    depth_range = _save_outputs(
        rgb, depth, semantic_color, points, point_labels, cube_center
    )

    metadata = {
        "stage": stage.GetRootLayer().identifier,
        "source": "single synchronized live Isaac Sim RGB-D frame plus semantic annotator",
        "camera_position_m": list(CAMERA_POSITION_M),
        "camera_look_at_m": list(CAMERA_LOOK_AT_M),
        "semantic_targets": applied,
        "semantic_id_to_class": {str(key): value for key, value in id_to_class.items()},
        "semantic_info_keys": sorted(str(key) for key in semantic_info.keys()),
        "depth_range_m": list(depth_range),
        "point_count": int(len(points)),
        "class_point_counts": {str(label): int(np.count_nonzero(point_labels == label)) for label in np.unique(point_labels)},
        "cube_center_m": cube_center.tolist(),
        "cube_center_sample_count": cube_center_sample_count,
    }
    (OUTPUT_DIR / "capture_metadata.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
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
        "message": "Full-scene semantic capture scheduled",
        "result_path": str(OUTPUT_DIR / "capture_result.json"),
    }
}
