"""Isaac-side capture of one forced-corner autonomous run as PNG frames."""

import asyncio
import builtins
import json
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.timeline
from isaacsim.core.utils.rotations import lookat_to_quatf
from isaacsim.sensors.camera import Camera
from pxr import Gf


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "validated_boundary_capture_config.json"

old_task = getattr(builtins, "_yumi_validated_boundary_capture_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

settings = json.loads(CONFIG.read_text(encoding="utf-8"))
frame_dir = Path(settings["frame_dir"])
status_path = Path(settings["status_path"])
corner_number = int(settings["corner_number"])
total_corners = int(settings.get("total_corners", 4))
corner_xy = [float(value) for value in settings["corner_xy"]]

controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__validated_boundary_video_capture__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)
controller = builtins._yumi_final_autonomous_pick_place


async def updates(count=1):
    app = omni.kit.app.get_app()
    for _ in range(count):
        await app.next_update_async()


async def capture_run():
    from PIL import Image, ImageDraw, ImageFont

    frame_dir.mkdir(parents=True, exist_ok=True)
    for old_frame in frame_dir.glob("*.png"):
        old_frame.unlink()

    # Pull back enough to keep the complete base and both arms inside 16:9,
    # while retaining the same three-quarter angle on the gripper workspace.
    position = Gf.Vec3f(2.45, -3.15, 1.90)
    look_at = Gf.Vec3f(0.05, -0.05, 0.32)
    q = lookat_to_quatf(look_at, position, Gf.Vec3f(0.0, 0.0, 1.0))
    qi = q.GetImaginary()
    orientation = np.array([q.GetReal(), qi[0], qi[1], qi[2]])
    camera = Camera(
        prim_path="/World/FourCornerPresentationCamera",
        position=np.array(position),
        orientation=orientation,
        resolution=(1280, 720),
        frequency=20,
    )
    camera.set_world_pose(position=np.array(position), orientation=orientation, camera_axes="usd")
    camera.set_clipping_range(near_distance=0.01, far_distance=12.0)
    camera.initialize()

    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    await updates(8)
    timeline.set_current_time(0.0)
    timeline.play()
    await updates(5)

    frame_number = 0
    capture_started = False
    phase_labels = {
        "approach_above_cube": "Approach",
        "descend_to_cube": "Descend",
        "settle_open": "Pickup contact",
        "close_gripper": "Grasp",
        "lift": "Lift",
        "transport": "Move above target",
        "lower_to_place": "Placement contact",
        "place_hold": "Placement contact",
        "release": "Release",
        "retreat": "Retreat",
        "final_settle": "Complete",
    }

    # Saving every sixth 60 Hz update and encoding at 20 fps gives a clear 2x edit.
    for update_number in range(4200):
        await updates()
        phase = str(getattr(controller, "phase", ""))
        if phase not in ("prepare", "camera_warmup"):
            capture_started = True
        if capture_started and update_number % 6 == 0:
            rgb = camera.get_rgb(device="cpu")
            if rgb is not None:
                image = Image.fromarray(np.asarray(rgb, dtype=np.uint8))
                draw = ImageDraw.Draw(image)
                title = f"Run {corner_number}/{total_corners}  |  Boundary point: ({corner_xy[0]:.3f}, {corner_xy[1]:.3f}) m"
                subtitle = phase_labels.get(phase, phase.replace("_", " ").title())
                draw.rounded_rectangle((28, 24, 650, 100), radius=12, fill=(5, 12, 20, 205))
                draw.text((48, 38), title, fill=(255, 255, 255), font=ImageFont.load_default(size=22))
                draw.text((48, 70), subtitle, fill=(102, 231, 255), font=ImageFont.load_default(size=18))
                image.save(frame_dir / f"frame_{frame_number:05d}.png")
                frame_number += 1
        if getattr(controller, "done", False):
            break

    await updates(8)
    result_path = ROOT / "final_autonomous_pick_place_result.json"
    result = json.loads(result_path.read_text(encoding="utf-8")) if result_path.exists() else {}
    passed = bool(result.get("passed"))
    status = {
        "complete": True,
        "passed": passed,
        "corner_number": corner_number,
        "corner_xy": corner_xy,
        "frame_count": frame_number,
        "frame_dir": str(frame_dir),
        "run_id": result.get("run_id"),
        "failure_reason": result.get("failure_reason") or result.get("reason"),
        "camera_position_m": list(position),
        "camera_look_at_m": list(look_at),
    }
    status_path.write_text(json.dumps(status, indent=2), encoding="utf-8")
    timeline.pause()
    camera.destroy()


builtins._yumi_validated_boundary_capture_task = asyncio.ensure_future(capture_run())
