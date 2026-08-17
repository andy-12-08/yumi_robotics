"""Render YuMi without task objects and overlay the qualified pickup polygon."""

import asyncio
import builtins
import json
import math
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.timeline
from isaacsim.core.utils.rotations import lookat_to_quatf
from isaacsim.sensors.camera import Camera
from pxr import Gf


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT.parent / "images" / "yumi_validated_pickup_region.png"
STATUS = ROOT.parent / "images" / "yumi_validated_pickup_region.json"

old_task = getattr(builtins, "_yumi_pickup_region_image_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__pickup_region_image_capture__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)
controller = builtins._yumi_final_autonomous_pick_place


async def updates(count=1):
    app = omni.kit.app.get_app()
    for _ in range(count):
        await app.next_update_async()


def dashed_line(draw, start, end, fill, width=7, dash=18, gap=12):
    x0, y0 = start
    x1, y1 = end
    length = math.hypot(x1 - x0, y1 - y0)
    if length <= 0:
        return
    ux, uy = (x1 - x0) / length, (y1 - y0) / length
    distance = 0.0
    while distance < length:
        segment_end = min(length, distance + dash)
        draw.line(
            (x0 + ux * distance, y0 + uy * distance,
             x0 + ux * segment_end, y0 + uy * segment_end),
            fill=fill, width=width,
        )
        distance += dash + gap


async def capture():
    from PIL import Image, ImageDraw, ImageFont

    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    await updates(8)

    # Remove only task visualization objects; retain the complete YuMi scene.
    for path in (ns["CUBE_PATH"], ns["PLACE_MARKER_PATH"], ns["PERCEPTION_MARKER_PATH"], *ns["LEGACY_PLACE_MARKER_PATHS"]):
        if controller.stage.GetPrimAtPath(path):
            controller.stage.RemovePrim(path)

    position = Gf.Vec3f(2.45, -3.15, 1.90)
    look_at = Gf.Vec3f(0.05, -0.05, 0.32)
    q = lookat_to_quatf(look_at, position, Gf.Vec3f(0.0, 0.0, 1.0))
    qi = q.GetImaginary()
    orientation = np.array([q.GetReal(), qi[0], qi[1], qi[2]])
    camera = Camera(
        prim_path="/World/PickupTrapezoidPresentationCamera",
        position=np.array(position), orientation=orientation,
        resolution=(1600, 900), frequency=20,
    )
    camera.set_world_pose(position=np.array(position), orientation=orientation, camera_axes="usd")
    camera.set_clipping_range(near_distance=0.01, far_distance=12.0)
    camera.initialize()
    timeline.play()
    await updates(16)

    rgb = camera.get_rgb(device="cpu")
    if rgb is None:
        raise RuntimeError("Presentation camera returned no RGB frame")
    polygon_world = np.asarray(
        [[point[0], point[1], 0.004] for point in ns["QUALIFIED_PICKUP_POLYGON_XY"]],
        dtype=float,
    )
    pixels = np.asarray(camera.get_image_coords_from_world_points(polygon_world), dtype=float)
    polygon_pixels = [(float(pixel[0]), float(pixel[1])) for pixel in pixels]

    image = Image.fromarray(np.asarray(rgb, dtype=np.uint8)).convert("RGB")
    draw = ImageDraw.Draw(image, "RGBA")
    # Soft presentation red: visible against the pale floor without dominating it.
    red = (255, 132, 126, 255)
    for index, start in enumerate(polygon_pixels):
        dashed_line(draw, start, polygon_pixels[(index + 1) % len(polygon_pixels)], red)
        radius = 8
        draw.ellipse((start[0] - radius, start[1] - radius, start[0] + radius, start[1] + radius), fill=red)

    label = "Validated cube pickup region"
    font = ImageFont.load_default(size=25)
    box = draw.textbbox((0, 0), label, font=font)
    label_width = box[2] - box[0]
    draw.rounded_rectangle((35, 30, 75 + label_width, 82), radius=12, fill=(5, 12, 20, 220))
    draw.text((55, 43), label, fill=(255, 255, 255, 255), font=font)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    image.save(OUT)
    STATUS.write_text(json.dumps({
        "complete": True,
        "file": str(OUT),
        "qualified_polygon_world_xy_m": ns["QUALIFIED_PICKUP_POLYGON_XY"],
        "projected_polygon_pixels": polygon_pixels,
        "cube_removed": not bool(controller.stage.GetPrimAtPath(ns["CUBE_PATH"])),
        "target_removed": not bool(controller.stage.GetPrimAtPath(ns["PLACE_MARKER_PATH"])),
        "resolution": [1600, 900],
    }, indent=2), encoding="utf-8")
    timeline.pause()
    camera.destroy()


def record_completion(task):
    if task.cancelled() or task.exception() is None:
        return
    STATUS.write_text(json.dumps({
        "complete": False,
        "error": repr(task.exception()),
    }, indent=2), encoding="utf-8")


builtins._yumi_pickup_region_image_task = asyncio.ensure_future(capture())
builtins._yumi_pickup_region_image_task.add_done_callback(record_completion)
