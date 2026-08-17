"""Capture one deliberately failing outside-boundary run as labeled PNG frames."""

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
CONFIG = ROOT / "failure_capture_config.json"
settings = json.loads(CONFIG.read_text(encoding="utf-8"))
frame_dir = Path(settings["frame_dir"])
status_path = Path(settings["status_path"])

old_task = getattr(builtins, "_yumi_failure_capture_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

loader = ROOT / "scripts" / "run_expanded_pickup_experiment.py"
exec(compile(loader.read_text(encoding="utf-8"), str(loader), "exec"), {"__file__": str(loader), "__name__": "__failure_capture_loader__"})
controller = builtins._yumi_final_autonomous_pick_place


async def updates(count=1):
    app = omni.kit.app.get_app()
    for _ in range(count):
        await app.next_update_async()


def annotate(image, phase, failed=False, detail=None, target_pixel=None):
    from PIL import ImageDraw, ImageFont
    draw = ImageDraw.Draw(image, "RGBA")
    font_title = ImageFont.load_default(size=21)
    font_phase = ImageFont.load_default(size=17)
    draw.rounded_rectangle((25, 20, 790, 104), radius=12, fill=(5, 12, 20, 220))
    draw.text((44, 34), settings["display_title"], fill=(255, 255, 255, 255), font=font_title)
    color = (255, 80, 80, 255) if failed else (102, 231, 255, 255)
    text = f"FAILED SAFELY: {settings['short_reason']}" if failed else f"Controller phase: {phase.replace('_', ' ')}"
    draw.text((44, 70), text, fill=color, font=font_phase)
    if detail:
        draw.rounded_rectangle((25, 620, 930, 700), radius=12, fill=(5, 12, 20, 225))
        draw.text((44, 636), detail, fill=(255, 196, 72, 255), font=font_phase)
        draw.text((44, 668), "Red X = rejected contact target; no grasp or lift command was issued.",
                  fill=(255, 110, 110, 255), font=font_phase)
        if target_pixel is not None:
            px, py = target_pixel
            draw.line((px, py - 75, px, py - 18), fill=(255, 55, 55, 255), width=7)
            draw.line((px - 20, py - 20, px + 20, py + 20), fill=(255, 55, 55, 255), width=7)
            draw.line((px + 20, py - 20, px - 20, py + 20), fill=(255, 55, 55, 255), width=7)


async def capture():
    from PIL import Image
    frame_dir.mkdir(parents=True, exist_ok=True)
    for old in frame_dir.glob("*.png"):
        old.unlink()

    position = Gf.Vec3f(2.45, -3.15, 1.90)
    look_at = Gf.Vec3f(0.05, -0.05, 0.32)
    q = lookat_to_quatf(look_at, position, Gf.Vec3f(0.0, 0.0, 1.0))
    qi = q.GetImaginary()
    orientation = np.array([q.GetReal(), qi[0], qi[1], qi[2]])
    camera = Camera(
        prim_path="/World/FailureExampleCamera", position=np.array(position),
        orientation=orientation, resolution=(1280, 720), frequency=20,
    )
    camera.set_world_pose(position=np.array(position), orientation=orientation, camera_axes="usd")
    camera.set_clipping_range(near_distance=0.01, far_distance=12.0)
    camera.initialize()
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    await updates(8)
    timeline.set_current_time(0.0)
    timeline.play()

    frame_number = 0
    last_image = None
    for update_number in range(900):
        await updates()
        if update_number % 6 == 0:
            rgb = camera.get_rgb(device="cpu")
            if rgb is not None:
                last_image = Image.fromarray(np.asarray(rgb, dtype=np.uint8)).convert("RGB")
                phase = str(getattr(controller, "phase", "camera_warmup"))
                retries = len(getattr(controller, "planning_startup_errors", []))
                if retries:
                    phase = f"IK planning retry {retries}; drives locked"
                annotate(last_image, phase)
                last_image.save(frame_dir / f"frame_{frame_number:05d}.png")
                frame_number += 1
        if getattr(controller, "done", False):
            break

    await updates(5)
    result_path = ROOT / "final_autonomous_pick_place_result.json"
    result = json.loads(result_path.read_text(encoding="utf-8")) if result_path.exists() else {}
    failure_reason = str(result.get("failure_reason") or "")
    diagnostic_motion = None

    # An IK failure normally occurs before the production controller moves at
    # all.  For presentation evidence, replay only solutions independently
    # proven attainable: ready -> approach -> progressively lower valid poses.
    # The diagnostic stops before the first rejected pose and never commands
    # an unsafe/unvalidated joint target.
    if settings.get("diagnostic_replay", False) and "IK failed" in failure_reason:
        ns = getattr(builtins, "_yumi_expanded_pickup_namespace", None)
        if ns is not None:
            # The production controller has already set done=True and will no
            # longer issue commands. Resume physics solely so validated drive
            # targets visibly articulate in this diagnostic replay.
            timeline.play()
            await updates(8)
            xy = [float(value) for value in settings["xy_m"]]
            tcp_xy = ns["corrected_tcp_xy"](xy)
            contact_z = float(ns["GROUND_CUBE_Z"])
            clearance = float(ns["MIN_VERTICAL_CLEARANCE_M"])
            diagnostic_poses = []
            last_valid_z = None
            rejected_z = None
            try:
                diagnostic_seed = list(getattr(controller, "recovery_pose", ns["RIGHT_READY"]))
                approach = ns["solve_dls_tcp_pose"](
                    [tcp_xy[0], tcp_xy[1], contact_z + clearance],
                    ns["LIFT_GRIPPER_BASE_ROT"], diagnostic_seed, "diagnostic_approach",
                )
                diagnostic_poses.append(("attainable approach", list(approach["pose"])))
                last_valid_z = contact_z + clearance
                seed = list(approach["pose"])
                # Search downward and retain only poses that satisfy the exact
                # production IK tolerances.  The first failure defines the
                # visible reach/orientation boundary for this coordinate.
                step = 0
                z = contact_z + clearance - 0.005
                while z >= contact_z - 1e-6:
                    step += 1
                    try:
                        solved = ns["solve_dls_tcp_pose"](
                            [tcp_xy[0], tcp_xy[1], z], ns["PICK_GRIPPER_BASE_ROT"],
                            seed, f"diagnostic_descent_{step}",
                        )
                    except Exception:
                        rejected_z = z
                        break
                    seed = list(solved["pose"])
                    last_valid_z = z
                    diagnostic_poses.append((f"reachable descent pose, {max(0.0, (z-contact_z)*1000):.0f} mm above contact", seed))
                    z -= 0.005
            except Exception:
                diagnostic_poses = []

            current = list(getattr(controller, "last_command_pose", ns["RIGHT_READY"]))
            for label, target in diagnostic_poses:
                for interpolation_step in range(1, 13):
                    alpha = ns["smoothstep"](interpolation_step / 12.0)
                    pose = ns["lerp_pose"](current, target, alpha)
                    ns["set_arm_pose"](controller.stage, ns["RIGHT_ARM_JOINTS"], pose)
                    await updates(4)
                    if interpolation_step % 2 == 0:
                        rgb = camera.get_rgb(device="cpu")
                        if rgb is not None:
                            last_image = Image.fromarray(np.asarray(rgb, dtype=np.uint8)).convert("RGB")
                            annotate(last_image, f"DIAGNOSTIC REPLAY: {label}")
                            last_image.save(frame_dir / f"frame_{frame_number:05d}.png")
                            frame_number += 1
                current = list(target)

            if diagnostic_poses:
                remaining_mm = max(0.0, ((last_valid_z or contact_z) - contact_z) * 1000.0)
                rejected_mm = None if rejected_z is None else max(0.0, (rejected_z - contact_z) * 1000.0)
                diagnostic_motion = {
                    "performed": True,
                    "last_reachable_height_above_contact_mm": round(remaining_mm, 1),
                    "first_rejected_height_above_contact_mm": None if rejected_mm is None else round(rejected_mm, 1),
                    "lift_started": False,
                    "outcome": ("contact_pose_rejected" if rejected_z is not None else
                                "staged_descent_reached_contact_but_production_direct_transition_failed"),
                }
                if last_image is not None:
                    evidence = last_image.copy()
                    projected = np.asarray(camera.get_image_coords_from_world_points(
                        np.asarray([[tcp_xy[0], tcp_xy[1], contact_z]], dtype=float)
                    ), dtype=float)
                    target_pixel = tuple(projected[0, :2]) if projected.size >= 2 else None
                    if rejected_z is None:
                        detail = "Staged replay reached contact; production's direct approach-to-contact transition failed. Lift was not run."
                    else:
                        rejected_label = "contact pose" if rejected_mm == 0.0 else f"next descent ({rejected_mm:.0f} mm above contact)"
                        detail = f"Last reachable pose remains {remaining_mm:.0f} mm above contact; {rejected_label} failed IK."
                    annotate(evidence, "DIAGNOSTIC STOP", failed=True,
                             detail=detail,
                             target_pixel=target_pixel)
                    for _ in range(35):
                        evidence.save(frame_dir / f"frame_{frame_number:05d}.png")
                        frame_number += 1
                    last_image = evidence

    if last_image is not None:
        failed_image = last_image.copy()
        annotate(failed_image, str(getattr(controller, "phase", "failed")), failed=True)
        for _ in range(24):
            failed_image.save(frame_dir / f"frame_{frame_number:05d}.png")
            frame_number += 1
    status_path.write_text(json.dumps({
        "complete": True, "expected_failure": not bool(result.get("passed")),
        "controller_passed": bool(result.get("passed")), "frame_count": frame_number,
        "xy_m": settings["xy_m"], "gif_name": settings["gif_name"],
        "category": settings["category"], "fixability": settings["fixability"],
        "failure_reason": result.get("failure_reason"),
        "diagnostic_motion": diagnostic_motion,
        "camera_errors": result.get("camera", {}).get("startup_errors") or [],
        "planning_startup_errors": result.get("planning_startup_errors") or [],
    }, indent=2), encoding="utf-8")
    timeline.pause()
    camera.destroy()


builtins._yumi_failure_capture_task = asyncio.ensure_future(capture())
