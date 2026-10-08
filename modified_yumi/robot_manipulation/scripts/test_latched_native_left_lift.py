"""Latch the native jaws on bilateral contact, then perform a gated short lift."""
import asyncio, builtins, json
from pathlib import Path
import numpy as np
import omni.kit.app, omni.physx, omni.timeline
from pxr import PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
from bimanual.configuration import load_config
from bimanual.contacts import PhysicalContactTracker
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage

project=Path(__file__).resolve().parents[1]
settings=json.loads((project/"config/left_cumotion_pipeline.json").read_text())
solution=json.loads((project/".runtime/retargeted_left_reference_pose.json").read_text())
config=load_config(project/"config/bimanual_pick_place.json")
stage=active_stage();controller=DualArmDriveController(stage)
body=stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1"));mesh=stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1/Mesh"))
tracker=PhysicalContactTracker(body,config.robot_root_path,config.left_grasp_rotation)
for prim in (mesh,)+tuple(stage.GetPrimAtPath(Sdf.Path(f"/yumi/gripper_l_finger_{s}/collisions/finger/node_STL_BINARY_")) for s in ("l","r")):
 PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
def center():
 r=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render]).ComputeWorldBound(body).ComputeAlignedRange();return np.asarray((r.GetMin()+r.GetMax())*.5,float)
async def run():
 app=omni.kit.app.get_app();timeline=omni.timeline.get_timeline_interface();timeline.stop();await app.next_update_async()
 UsdPhysics.MassAPI.Apply(body).CreateMassAttr().Set(.005)
 for name,value,kind in (("physxRigidBody:enableCCD",True,Sdf.ValueTypeNames.Bool),("physxRigidBody:solverPositionIterationCount",64,Sdf.ValueTypeNames.UInt),("physxRigidBody:solverVelocityIterationCount",16,Sdf.ValueTypeNames.UInt),("physxRigidBody:linearDamping",.5,Sdf.ValueTypeNames.Float),("physxRigidBody:angularDamping",5.,Sdf.ValueTypeNames.Float),("physxRigidBody:maxAngularVelocity",.5,Sdf.ValueTypeNames.Float)):
  (body.GetAttribute(name) or body.CreateAttribute(name,kind)).Set(value)
 material=UsdShade.Material(stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1/Looks/Diffuse_3")))
 if material and material.GetPrim().IsValid():
  api=UsdPhysics.MaterialAPI.Apply(material.GetPrim());api.CreateStaticFrictionAttr().Set(20.);api.CreateDynamicFrictionAttr().Set(20.);api.CreateRestitutionAttr().Set(0.)
  for prim in (mesh,)+tuple(stage.GetPrimAtPath(Sdf.Path(f"/yumi/gripper_l_finger_{s}/collisions/finger/node_STL_BINARY_")) for s in ("l","r")):
   UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,materialPurpose="physics")
 body.GetAttribute("physics:kinematicEnabled").Set(True)
 grasp=np.asarray(settings["fixed_poses_deg"]["grasp"],float);lift=np.asarray(solution["lift_pose_deg"],float)
 controller.command_arm("l",grasp,synchronize_state=True);controller.command_arm("r",np.asarray(config.right_park_pose_deg,float),synchronize_state=True);controller.command_gripper("l",config.open_gripper_m,60.)
 timeline.play();sub=omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(tracker.on_contact_report)
 latch=None;stable=0
 for frame in range(180):
  tracker.set_frame(frame);opening=config.open_gripper_m+(config.closed_gripper_m-config.open_gripper_m)*min(1.,frame/150.)
  contacts=tracker.current_contacts(4);stable=stable+1 if contacts["l_l"] and contacts["l_r"] else 0
  if stable>=3 and latch is None:latch=max(opening,.00694)
  controller.command_gripper("l",latch if latch is not None else opening,config.gripper_force_n);await app.next_update_async()
  if latch is not None and stable>=8:break
 initial=center();result={"latched_opening_m":latch,"initial_center_m":initial.tolist(),"bilateral_at_latch":latch is not None}
 if latch is None:
  result.update(success=False,reason="no_stable_bilateral_contact");timeline.pause();(project/".runtime/latched_native_left_lift.json").write_text(json.dumps(result,indent=2));return
 body.GetAttribute("physics:kinematicEnabled").Set(False)
 minimum_z=initial[2]
 for frame in range(180):
  tracker.set_frame(180+frame);t=(frame+1)/180.;s=t*t*(3.-2.*t);controller.command_arm("l",grasp+(lift-grasp)*s,synchronize_state=True);controller.command_gripper("l",latch,config.gripper_force_n);await app.next_update_async();minimum_z=min(minimum_z,center()[2])
 final=center();rise=float(final[2]-initial[2]);retained=rise>.045 and minimum_z>initial[2]-.012
 result.update(success=retained,final_center_m=final.tolist(),rise_m=rise,minimum_center_z_m=float(minimum_z),current_contacts=tracker.current_contacts(30),finger_evidence=tracker.evidence)
 if not retained:controller.command_gripper("l",config.open_gripper_m,60.)
 timeline.pause();builtins._latched_native_left_lift_subscription=sub;(project/".runtime/latched_native_left_lift.json").write_text(json.dumps(result,indent=2))
builtins._latched_native_left_lift=asyncio.ensure_future(run());CONNECTOR_RESULT={"accepted":True,"mode":"latched_short_lift"}
