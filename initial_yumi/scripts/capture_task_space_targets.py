"""Run the autonomous controller and capture its five exact task-space targets."""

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
OUT_DIR = ROOT.parent / "images" / "task-space target images"
OUT_DIR.mkdir(parents=True, exist_ok=True)
STATUS = OUT_DIR / "task_space_target_capture.json"

old_task = getattr(builtins, "_yumi_task_target_capture_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
experiment_config_path = ROOT / "ideal_robotic_system_experiment_config.json"
original_experiment_config = experiment_config_path.read_text(encoding="utf-8") if experiment_config_path.exists() else None
# Use a proven interior point for a deterministic publication capture.  The
# user's prior experiment override is restored when capture finishes.
experiment_config_path.write_text(json.dumps({"forced_initial_cube_xy": [0.335, -0.185]}, indent=2), encoding="utf-8")
ns = {"__file__": str(controller_path), "__name__": "__task_target_capture__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)
controller = builtins._yumi_final_autonomous_pick_place


async def updates(count=1):
    app = omni.kit.app.get_app()
    for _ in range(count):
        await app.next_update_async()


async def run_and_capture():
    from PIL import Image

    # Three-quarter view: complete right arm plus a readable gripper/work area.
    position = Gf.Vec3f(2.10, -2.70, 1.65)
    look_at = Gf.Vec3f(0.05, -0.05, 0.32)
    q = lookat_to_quatf(look_at, position, Gf.Vec3f(0.0, 0.0, 1.0))
    qi = q.GetImaginary()
    orientation = np.array([q.GetReal(), qi[0], qi[1], qi[2]])
    camera = Camera(
        prim_path="/World/TaskSpaceTargetCaptureCamera",
        position=np.array(position),
        orientation=orientation,
        resolution=(1600, 1000),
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

    # Capture late enough in each target hold/end-point for articulation tracking.
    capture_specs = {
        "approach_above_cube": (ns["APPROACH_FRAMES"] - 2, "01_approach_target.png", "approach_target"),
        "settle_open": (ns["APPROACH_FRAMES"] + ns["DESCEND_FRAMES"] + 12, "02_pickup_contact_target.png", "pick_target"),
        "lift": (ns["APPROACH_FRAMES"] + ns["DESCEND_FRAMES"] + ns["SETTLE_OPEN_FRAMES"] + ns["CLOSE_FRAMES"] + ns["LIFT_FRAMES"] - 2, "03_lift_target.png", "lift_target"),
        "transport": (ns["APPROACH_FRAMES"] + ns["DESCEND_FRAMES"] + ns["SETTLE_OPEN_FRAMES"] + ns["CLOSE_FRAMES"] + ns["LIFT_FRAMES"] + ns["TRANSPORT_FRAMES"] - 2, "04_above_placement_target.png", "place_above_target"),
        "place_hold": (ns["APPROACH_FRAMES"] + ns["DESCEND_FRAMES"] + ns["SETTLE_OPEN_FRAMES"] + ns["CLOSE_FRAMES"] + ns["LIFT_FRAMES"] + ns["TRANSPORT_FRAMES"] + ns["LOWER_FRAMES"] + 18, "05_placement_contact_target.png", "place_target"),
    }
    saved = {}

    def projected(point):
        if point is None:
            return None
        pixels = np.asarray(camera.get_image_coords_from_world_points(
            np.asarray([point], dtype=float)
        ), dtype=float)
        return [float(pixels[0, 0]), float(pixels[0, 1])]

    def vec(value):
        return [float(v) for v in value] if value is not None else None
    for _ in range(4200):
        await updates()
        phase = str(getattr(controller, "phase", ""))
        attempt_frame = int(getattr(controller, "attempt_frame", -1))
        spec = capture_specs.get(phase)
        if spec and spec[2] not in saved and attempt_frame >= spec[0]:
            await updates(2)
            rgb = camera.get_rgb(device="cpu")
            if rgb is not None:
                path = OUT_DIR / spec[1]
                Image.fromarray(np.asarray(rgb, dtype=np.uint8)).save(path)
                cube = ns["world_translation"](controller.stage, ns["CUBE_PATH"])
                finger_ref = ns["finger_reference"](controller.stage)
                finger_midpoint = finger_ref[0] if finger_ref is not None else None
                details = controller.planner_details
                pick = details.get("pick_target")
                approach = details.get("approach_target")
                place = details.get("place_target")
                place_above = details.get("place_above_target")
                marker_xy = ns["resolve_place_xy"](controller.stage)
                marker_world = ns["world_translation"](controller.stage, ns["PLACE_MARKER_PATH"])
                # The correction reference is marker x-y evaluated at contact z;
                # this separates horizontal calibration from vertical clearance.
                marker_at_contact = ([float(marker_xy[0]), float(marker_xy[1]), float(place[2])]
                                     if marker_xy is not None and place is not None else None)
                saved[spec[2]] = {
                    "file": str(path),
                    "phase": phase,
                    "attempt_frame": attempt_frame,
                    "cube_center_m": vec(cube),
                    "finger_midpoint_m": vec(finger_midpoint),
                    "planned_target_m": details.get(spec[2]),
                    "geometry_world_m": {
                        "cube_center": vec(cube),
                        "finger_midpoint": vec(finger_midpoint),
                        "pick_contact": vec(pick),
                        "approach": vec(approach),
                        "place_marker_center": vec(marker_world),
                        "place_marker_at_contact_z": vec(marker_at_contact),
                        "place_contact": vec(place),
                        "place_above": vec(place_above),
                    },
                    "geometry_pixel": {
                        "cube_center": projected(cube),
                        "finger_midpoint": projected(finger_midpoint),
                        "pick_contact": projected(pick),
                        "approach": projected(approach),
                        "place_marker_center": projected(marker_world),
                        "place_marker_at_contact_z": projected(marker_at_contact),
                        "place_contact": projected(place),
                        "place_above": projected(place_above),
                    },
                }
        if getattr(controller, "done", False):
            break

    await updates(8)
    result_path = ROOT / "final_autonomous_pick_place_result.json"
    result = json.loads(result_path.read_text(encoding="utf-8")) if result_path.exists() else {}
    required = {"approach_target", "pick_target", "lift_target", "place_above_target", "place_target"}
    status = {
        "passed_run": bool(result.get("passed")),
        "complete": required.issubset(saved),
        "saved": saved,
        "camera_position_m": list(position),
        "camera_look_at_m": list(look_at),
        "result_reason": result.get("failure_reason") or result.get("reason"),
    }
    STATUS.write_text(json.dumps(status, indent=2), encoding="utf-8")
    timeline.pause()
    camera.destroy()
    if original_experiment_config is None:
        experiment_config_path.unlink(missing_ok=True)
    else:
        experiment_config_path.write_text(original_experiment_config, encoding="utf-8")


builtins._yumi_task_target_capture_task = asyncio.ensure_future(run_and_capture())
