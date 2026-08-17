"""Capture conference frames from a real, camera-driven physics run.

This script never repositions the cube. Frames are retained only when the final
autonomous controller reports a successful run and live geometry confirms the
expected contact/height condition for each phase.
"""

import asyncio
import builtins
import json
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.kit.viewport.utility as viewport_utility
import omni.timeline
from isaacsim.core.utils.rotations import lookat_to_quatf
from isaacsim.sensors.camera import Camera
from pxr import Gf, UsdGeom


ROOT = Path(__file__).resolve().parents[1]
ASSET_DIR = ROOT / "docs" / "conference_assets"
ASSET_DIR.mkdir(parents=True, exist_ok=True)
RESULT = ROOT / "final_autonomous_pick_place_result.json"
STATUS = ROOT / "docs" / "conference_physics_capture.json"

old_task = getattr(builtins, "_yumi_conference_capture_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

final_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(final_path), "__name__": "__conference_physics_run__"}
exec(compile(final_path.read_text(encoding="utf-8"), str(final_path), "exec"), ns)
controller = builtins._yumi_final_autonomous_pick_place


async def updates(count=1):
    app = omni.kit.app.get_app()
    for _ in range(count):
        await app.next_update_async()


async def capture_real_run():
    from PIL import Image

    # Copy the exact active viewport pose selected by the user.
    viewport = viewport_utility.get_active_viewport()
    source_prim = controller.stage.GetPrimAtPath(str(viewport.camera_path))
    if not source_prim:
        raise RuntimeError(f"Active viewport camera does not exist: {viewport.camera_path}")
    matrix = UsdGeom.Xformable(source_prim).ComputeLocalToWorldTransform(0)
    translation = matrix.ExtractTranslation()
    rotation = matrix.ExtractRotationQuat()
    imaginary = rotation.GetImaginary()
    position = np.array([translation[0], translation[1], translation[2]])
    orientation = np.array([rotation.GetReal(), imaginary[0], imaginary[1], imaginary[2]])
    camera = Camera(
        prim_path="/World/ConferencePhysicsCamera",
        position=position,
        orientation=orientation,
        resolution=(1280, 720),
        frequency=20,
    )
    camera.set_world_pose(position=position, orientation=orientation, camera_axes="usd")
    camera.set_clipping_range(near_distance=0.01, far_distance=12.0)
    camera.initialize()

    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    await updates(8)
    timeline.set_current_time(0.0)
    timeline.play()
    await updates(5)

    saved = {}
    max_updates = 3600
    for _ in range(max_updates):
        await updates()
        phase = str(getattr(controller, "phase", ""))
        cube = ns["world_translation"](controller.stage, ns["CUBE_PATH"])
        distance = ns["cube_to_pad"](controller.stage)
        cube_z = float(cube[2]) if cube is not None else -1.0

        criterion = None
        filename = None
        if "approach" not in saved and phase in ("camera_warmup", "prepare", "approach", "descend"):
            criterion, filename = True, "physics_01_approach.png"
        elif "grasp" not in saved and phase == "close_gripper":
            criterion, filename = distance is not None and distance < 0.055, "physics_02_grasp.png"
        elif "lift" not in saved and phase == "lift":
            criterion, filename = cube_z > 0.060 and distance is not None and distance < 0.060, "physics_03_lift.png"
        elif "transport" not in saved and phase == "transport":
            criterion, filename = cube_z > 0.060 and distance is not None and distance < 0.060, "physics_04_transport.png"
        elif "place" not in saved and phase in ("lower_to_place", "place_hold"):
            criterion, filename = distance is not None and distance < 0.065, "physics_05_place.png"
        elif "release" not in saved and phase == "final_settle":
            criterion, filename = cube_z < 0.055 and distance is not None and distance > 0.060, "physics_06_release.png"

        if criterion and filename:
            rgb = camera.get_rgb(device="cpu")
            if rgb is not None:
                path = ASSET_DIR / filename
                Image.fromarray(np.asarray(rgb, dtype=np.uint8)).save(path)
                key = filename.split("_")[-1].split(".")[0]
                saved[key] = {"phase": phase, "cube_z_m": cube_z, "cube_to_pad_m": float(distance) if distance is not None else None}

        if getattr(controller, "done", False):
            break

    await updates(10)
    result = json.loads(RESULT.read_text(encoding="utf-8")) if RESULT.exists() else {}
    passed = bool(result.get("passed"))
    required = {"approach", "grasp", "lift", "transport", "place", "release"}
    complete = required.issubset(saved)
    if not (passed and complete):
        for path in ASSET_DIR.glob("physics_*.png"):
            path.unlink()
    STATUS.write_text(json.dumps({"passed_run": passed, "complete_sequence": complete, "saved": saved, "result_reason": result.get("reason"), "controller_done": bool(getattr(controller, "done", False)), "final_phase": str(getattr(controller, "phase", "")), "final_frame": int(getattr(controller, "frame", -1))}, indent=2), encoding="utf-8")
    timeline.pause()
    camera.destroy()


builtins._yumi_conference_capture_task = asyncio.ensure_future(capture_real_run())
