"""Physically screen native open/close grasps; never lift the chip."""
import asyncio, builtins, json
from pathlib import Path
import numpy as np
import omni.kit.app, omni.physx, omni.timeline
from pxr import PhysxSchema, Sdf
from bimanual.configuration import load_config
from bimanual.contacts import PhysicalContactTracker
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage

project=Path(__file__).resolve().parents[1]
solution=json.loads((project/".runtime/retargeted_left_reference_pose.json").read_text())
config=load_config(project/"config/bimanual_pick_place.json")
stage=active_stage();controller=DualArmDriveController(stage)
body=stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1"));mesh=stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1/Mesh"))
tracker=PhysicalContactTracker(body,config.robot_root_path,config.left_grasp_rotation)
for prim in (mesh,)+tuple(stage.GetPrimAtPath(Sdf.Path(f"/yumi/gripper_l_finger_{s}/collisions/finger/node_STL_BINARY_")) for s in ("l","r")):
 PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)

def min_obstruction():
 points=[p for row in tracker.left_arm_obstructions.values() for p in row.get("points",())]
 return min((float(p.get("separation_m",1.)) for p in points),default=1.)

async def run():
 app=omni.kit.app.get_app();timeline=omni.timeline.get_timeline_interface();timeline.stop();await app.next_update_async()
 body.GetAttribute("physics:kinematicEnabled").Set(True);timeline.play()
 sub=omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(tracker.on_contact_report);rows=[];frame=0
 for index,candidate in enumerate(solution["lateral_candidates"]):
  tracker.evidence.clear();tracker.diagnostics.clear();tracker.left_arm_obstructions.clear()
  controller.command_arm("l",np.asarray(candidate["pose_deg"],float),synchronize_state=True);controller.command_gripper("l",config.open_gripper_m,40.)
  for _ in range(12):tracker.set_frame(frame);frame+=1;await app.next_update_async()
  for step in range(90):
   opening=config.open_gripper_m+(config.closed_gripper_m-config.open_gripper_m)*min(1.,step/75.)
   controller.command_gripper("l",opening,80.)
   tracker.set_frame(frame);frame+=1;await app.next_update_async()
  contacts=tracker.current_contacts(20);penetration=min_obstruction()
  rows.append({"index":index,"midpoint_m":candidate["midpoint_m"],"pose_deg":candidate["pose_deg"],"contacts":contacts,"bilateral":bool(contacts["l_l"] and contacts["l_r"]),"opposing":tracker.has_opposing_grasp("l"),"minimum_fixture_separation_m":penetration,"obstruction_paths":[row.get("paths",()) for row in tracker.left_arm_obstructions.values()]})
 valid=[r for r in rows if r["bilateral"] and r["opposing"] and r["minimum_fixture_separation_m"]>=-.001]
 ranked=sorted(rows,key=lambda r:(not(r["bilateral"] and r["opposing"]),max(0.,-r["minimum_fixture_separation_m"]),abs(r["midpoint_m"][1])))
 result={"passed":bool(valid),"valid":valid,"best":valid[0] if valid else ranked[0],"candidates":rows}
 (project/".runtime/static_native_left_grasp_search.json").write_text(json.dumps(result,indent=2));timeline.pause();builtins._static_native_search_subscription=sub

builtins._static_native_left_search=asyncio.ensure_future(run())
CONNECTOR_RESULT={"accepted":True,"candidate_count":len(solution["lateral_candidates"]),"mode":"close_only_no_lift"}
