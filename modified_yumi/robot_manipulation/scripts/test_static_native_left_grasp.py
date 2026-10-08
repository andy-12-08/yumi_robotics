"""Close the native left jaws in place and pause; never lift or translate."""
import asyncio, builtins, json
from pathlib import Path

import numpy as np
import omni.kit.app, omni.physx, omni.timeline
from pxr import PhysxSchema, Sdf, UsdGeom

from bimanual.configuration import load_config
from bimanual.contacts import PhysicalContactTracker
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage

project = Path(__file__).resolve().parents[1]
settings = json.loads((project / "config/left_cumotion_pipeline.json").read_text())
config = load_config(project / "config/bimanual_pick_place.json")
stage = active_stage()
controller = DualArmDriveController(stage)
body = stage.GetPrimAtPath(Sdf.Path(config.object_path + "/Body1"))
mesh = stage.GetPrimAtPath(Sdf.Path(config.object_path + "/Body1/Mesh"))
tracker = PhysicalContactTracker(body, config.robot_root_path, config.left_grasp_rotation)

for prim in (mesh,) + tuple(
    stage.GetPrimAtPath(Sdf.Path(f"/yumi/gripper_l_finger_{side}/collisions/finger/node_STL_BINARY_"))
    for side in ("l", "r")
):
    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)

def center():
    box = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]).ComputeWorldBound(body).ComputeAlignedRange()
    return np.asarray((box.GetMin() + box.GetMax()) * .5, float)

async def run():
    app = omni.kit.app.get_app()
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    await app.next_update_async()
    body.GetAttribute("physics:kinematicEnabled").Set(True)
    controller.command_arm("l", np.asarray(settings["fixed_poses_deg"]["grasp"], float), synchronize_state=True)
    controller.command_arm("r", np.asarray(config.right_park_pose_deg, float), synchronize_state=True)
    controller.command_gripper("l", config.open_gripper_m, 40.0)
    timeline.play()
    before = center()
    sub = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(tracker.on_contact_report)
    latched_opening = None
    stable_bilateral = 0
    for frame in range(180):
        tracker.set_frame(frame)
        opening = config.open_gripper_m + (config.closed_gripper_m - config.open_gripper_m) * min(1.0, frame / 150.0)
        contacts = tracker.current_contacts(4)
        stable_bilateral = stable_bilateral + 1 if contacts["l_l"] and contacts["l_r"] else 0
        if stable_bilateral >= 3 and latched_opening is None:
            latched_opening = opening
        controller.command_gripper("l", latched_opening if latched_opening is not None else opening, min(config.gripper_force_n, 80.0))
        await app.next_update_async()
        if latched_opening is not None and stable_bilateral >= 15:
            break
    after = center()
    result = {
        "pose_deg": settings["fixed_poses_deg"]["grasp"],
        "before_center_m": before.tolist(),
        "after_center_m": after.tolist(),
        "body_motion_m": float(np.linalg.norm(after - before)),
        "current_contacts": tracker.current_contacts(30),
        "opposing_grasp": tracker.has_opposing_grasp("l"),
        "latched_opening_m": latched_opening,
        "finger_evidence": tracker.evidence,
        "finger_diagnostics": tracker.diagnostics,
        "left_obstructions": tracker.left_arm_obstructions,
    }
    (project / ".runtime/static_native_left_grasp.json").write_text(json.dumps(result, indent=2))
    timeline.pause()
    if hasattr(sub, "unsubscribe"):
        sub.unsubscribe()

def _done(task):
    try:
        task.result()
    except Exception as exc:
        (project / ".runtime/static_native_left_grasp_error.json").write_text(json.dumps({"type":type(exc).__name__,"error":repr(exc)},indent=2))
builtins._static_native_left_grasp = asyncio.ensure_future(run())
builtins._static_native_left_grasp.add_done_callback(_done)
CONNECTOR_RESULT = {"accepted": True, "mode": "close_only_no_lift"}
