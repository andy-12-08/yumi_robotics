"""Run the collision-free approach with jaws open and pause at grasp width."""
import asyncio,builtins,json
from pathlib import Path
import numpy as np
import omni.kit.app,omni.timeline
from bimanual.configuration import load_config
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage

p=Path(__file__).resolve().parents[1];cfg=load_config(p/"config/bimanual_pick_place.json")
plan=json.loads((p/".runtime/left_cumotion_plan.json").read_text());segments={r["name"]:np.asarray(r["samples_deg"],float) for r in plan["selected_segments"]}
controller=DualArmDriveController(active_stage());timeline=omni.timeline.get_timeline_interface()
async def run():
 timeline.stop();app=omni.kit.app.get_app();await app.next_update_async()
 controller.command_arm("l",cfg.left_park_pose_deg,synchronize_state=True);controller.command_gripper("l",.025,80.)
 timeline.play()
 for name in ("leave_joint_limit","home_to_approach_clear","approach_fixture","contact_ingress"):
  for pose in segments[name]:
   controller.command_arm("l",pose,synchronize_state=True);controller.command_gripper("l",.025,80.)
   await app.next_update_async()
 timeline.pause()
builtins._preview_side_ingress=asyncio.ensure_future(run())
CONNECTOR_RESULT={"accepted":True}
