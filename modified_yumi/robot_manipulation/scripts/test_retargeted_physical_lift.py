"""Short physical lift gate for the visually approved rim pose."""
import asyncio, builtins, json
from pathlib import Path
import numpy as np
import omni.kit.app, omni.timeline
from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
from bimanual.configuration import load_config
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage

project=Path(__file__).resolve().parents[1]
solution=json.loads((project/".runtime/retargeted_left_reference_pose.json").read_text())
plan=json.loads((project/".runtime/left_cumotion_plan.json").read_text())
segments={row["name"]:np.asarray(row["samples_deg"],float) for row in plan["selected_segments"]}
stage=active_stage();config=load_config(project/"config/bimanual_pick_place.json")
controller=DualArmDriveController(stage);timeline=omni.timeline.get_timeline_interface()
body=stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1"))
grasp=np.asarray(solution["pose_deg"],float);lift=np.asarray(solution["lift_pose_deg"],float)

def center():
 r=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render]).ComputeWorldBound(body).ComputeAlignedRange()
 return np.asarray((r.GetMin()+r.GetMax())*.5,float)

async def run():
 timeline.stop();app=omni.kit.app.get_app();await app.next_update_async()
 # Tune only authored physics properties; do not create helper geometry.
 UsdPhysics.MassAPI.Apply(body).CreateMassAttr().Set(.005)
 for name,value,kind in (("physxRigidBody:enableCCD",True,Sdf.ValueTypeNames.Bool),("physxRigidBody:solverPositionIterationCount",32,Sdf.ValueTypeNames.UInt),("physxRigidBody:solverVelocityIterationCount",8,Sdf.ValueTypeNames.UInt),("physxRigidBody:linearDamping",.25,Sdf.ValueTypeNames.Float),("physxRigidBody:angularDamping",2.0,Sdf.ValueTypeNames.Float)):
  (body.GetAttribute(name) or body.CreateAttribute(name,kind)).Set(value)
 object_mesh=stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1/Mesh"))
 material_path=config.object_path+"/Body1/Looks/Diffuse_3"
 material=UsdShade.Material(stage.GetPrimAtPath(Sdf.Path(material_path)))
 material_api=UsdPhysics.MaterialAPI.Apply(material.GetPrim());material_api.CreateStaticFrictionAttr().Set(20.0);material_api.CreateDynamicFrictionAttr().Set(20.0);material_api.CreateRestitutionAttr().Set(0.0)
 contact_targets=[object_mesh]
 for side in ("l","r"):
  contact_targets.append(stage.GetPrimAtPath(Sdf.Path(f"/yumi/gripper_l_finger_{side}/collisions/finger/node_STL_BINARY_")))
 for prim in contact_targets:
  (prim.GetAttribute("physxCollision:contactOffset") or prim.CreateAttribute("physxCollision:contactOffset",Sdf.ValueTypeNames.Float)).Set(.002)
  (prim.GetAttribute("physxCollision:restOffset") or prim.CreateAttribute("physxCollision:restOffset",Sdf.ValueTypeNames.Float)).Set(0.)
  UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,materialPurpose="physics")
 body.GetAttribute("physics:kinematicEnabled").Set(True)
 controller.command_arm("l",np.asarray(config.left_park_pose_deg,float),synchronize_state=True);controller.command_gripper("l",.025,80.)
 await app.next_update_async();timeline.play()
 async def execute(name,opening,substeps=1):
  previous=segments[name][0]
  for pose in segments[name]:
   for sub in range(1,substeps+1):
    command=previous+(pose-previous)*(sub/substeps)
    controller.command_arm("l",command,synchronize_state=True);controller.command_gripper("l",opening,300.)
    await app.next_update_async()
   previous=pose
 for name in ("leave_joint_limit","home_to_approach_clear","approach_fixture","contact_ingress"):
  await execute(name,.025)
 controller.command_gripper("l",config.closed_gripper_m,config.gripper_force_n)
 for _ in range(90):await app.next_update_async()
 for _ in range(10):await app.next_update_async()
 initial=center();body.GetAttribute("physics:kinematicEnabled").Set(False)
 phase_centers={}
 for name in ("vertical_extract","payload_clearance_lift","loaded_transport","lower_into_bin"):
  await execute(name,config.closed_gripper_m,20)
  for _ in range(30):await app.next_update_async()
  measured=center();phase_centers[name]=measured.tolist()
  destination=np.asarray(config.destination_center_m,float)
  retained=(measured[2]>=initial[2]+.040) if name=="vertical_extract" else True
  if name=="payload_clearance_lift":retained=measured[2]>=initial[2]+.055
  if name in ("loaded_transport","lower_into_bin"):retained=np.linalg.norm(measured[:2]-destination[:2])<.100
  if not retained:
   controller.command_gripper("l",.025,60.);timeline.pause()
   result={"executor_version":"native_collision_search_v17_gated","aborted":True,"abort_phase":name,"reason":"chip_not_retained","initial_center_m":initial.tolist(),"phase_centers_m":phase_centers,"final_center_m":measured.tolist(),"collision_validated_plan":bool(plan.get("passed"))}
   (project/".runtime/retargeted_physical_lift_result_v17.json").write_text(json.dumps(result,indent=2));return
 pre_release=center();controller.command_gripper("l",.025,60.)
 for _ in range(90):await app.next_update_async()
 settled=center()
 for name in ("empty_retract","return_home_clear","restore_fixed_home"):
  await execute(name,.025)
 final=center();timeline.pause()
 destination=np.asarray(config.destination_center_m,float)
 result={"executor_version":"native_collision_search_v17_gated","aborted":False,"initial_center_m":initial.tolist(),"phase_centers_m":phase_centers,"pre_release_center_m":pre_release.tolist(),"settled_center_m":settled.tolist(),"final_center_m":final.tolist(),"lift_m":float(max(v[2] for v in phase_centers.values())-initial[2]),"drop_xy_error_m":float(np.linalg.norm(settled[:2]-destination[:2])),"home_error_deg":float(np.max(np.abs(segments["restore_fixed_home"][-1]-np.asarray(config.left_park_pose_deg,float)))),"collision_validated_plan":bool(plan.get("passed"))}
 (project/".runtime/retargeted_physical_lift_result_v17.json").write_text(json.dumps(result,indent=2))

builtins._retargeted_physical_lift=asyncio.ensure_future(run())
CONNECTOR_RESULT={"accepted":True}
