"""Compute signed clearances between cuMotion right-arm spheres and table boxes."""
import json,sys
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.world import PlanningWorldFactory
P=HERE.parent;R=P.parents[1];A=R/"initial_yumi/pick_place_single_arm/.runtime";cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());stage=active_stage();task=load_config(P/"config/bimanual_pick_place.json")
solver=LulaKinematicsSolver(str(A/"yumi_lula_right_arm_descriptor.yaml"),str(A/"cumotion_yumi_right_arm/robot.urdf"));base=stage.GetPrimAtPath("/yumi/world/yumi_base_link");m=UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default());qq=m.ExtractRotationQuat();im=qq.GetImaginary();solver.set_robot_base_pose(np.asarray(m.ExtractTranslation()),np.asarray((qq.GetReal(),im[0],im[1],im[2])))
spheres={"yumi_link_1_r":[((0,0,.05),.035)],"yumi_link_3_r":[((0,0,.04),.035)],"yumi_link_5_r":[((0,0,.03),.030)],"yumi_link_7_r":[((0,0,.02),.025)],"gripper_r_base":[((0,0,.015),.030),((0,0,.045),.030),((0,0,.075),.030),((0,0,.105),.028),((0,0,.130),.025)]}
boxes=PlanningWorldFactory(stage,task,cfg)._table_boxes();margin=float(cfg["obstacle_safety_margin_m"])
def sphere_box(center,radius,bc,bs):
 lo=bc-bs/2;hi=bc+bs/2;nearest=np.minimum(np.maximum(center,lo),hi);outside=float(np.linalg.norm(center-nearest))
 if outside>0:return outside-radius-margin
 inside=float(np.min(np.r_[center-lo,hi-center]));return -(radius+margin+inside)
def audit(deg):
 q=np.radians(deg);rows=[]
 for link,items in spheres.items():
  p,rot=solver.compute_forward_kinematics(link,q);p=np.asarray(p);rot=np.asarray(rot)
  for si,(local,radius) in enumerate(items):
   c=p+rot@np.asarray(local);clearances=[sphere_box(c,radius,np.asarray(bc),np.asarray(bs)) for _,bc,bs in boxes];rows.append({"sphere":f"{link}:{si}","center_m":c.tolist(),"radius_m":radius,"minimum_clearance_m":min(clearances),"table_box":int(np.argmin(clearances))})
 return sorted(rows,key=lambda x:x["minimum_clearance_m"])
sol=json.loads((P/".runtime/right_pad_centered_grasp.json").read_text());val=json.loads((P/".runtime/right_pad_centered_path_validation.json").read_text());valid=[r for r in val["candidate_results"] if r["ingress_valid"]];poses={"home":cfg["fixed_poses_deg"]["home"],"home_clear":cfg["fixed_poses_deg"]["home_clear"],"home_exit":json.loads((P/".runtime/right_home_exit_candidates.json").read_text())["candidates"][0]["pose_deg"],"grasp":sol["grasp_pose_deg"]}
for row in valid[:4]:poses[f"valid_pregrasp_{row['candidate_index']}"]=sol["branch_candidates"][row["candidate_index"]]["pose_deg"]
out={name:audit(deg) for name,deg in poses.items()};path=P/".runtime/right_sphere_table_clearance.json";path.write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),"minimums":{k:v[0] for k,v in out.items()}}
