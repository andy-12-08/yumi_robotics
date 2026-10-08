"""Explore collision-free approach corridors to the corrected right grasp."""
import json, sys
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver
from pxr import UsdGeom

S=Path(__file__).resolve().parent
if str(S) not in sys.path:sys.path.insert(0,str(S))
for name in tuple(sys.modules):
    if name=="cumotion_pipeline" or name.startswith("cumotion_pipeline."):del sys.modules[name]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend, joint_length
from cumotion_pipeline.world import PlanningWorldFactory

P=S.parent;R=P.parents[1];A=R/"initial_yumi/pick_place_single_arm/.runtime"
cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());cfg["max_graph_iterations"]=5000;cfg["attempts_per_segment"]=8
task=load_config(P/"config/bimanual_pick_place.json")
aligned=json.loads((P/".runtime/right_grasp_alignment_candidates.json").read_text())["best"]
grasp=np.radians(aligned["pose_deg"])

def rv(m):
 c=float(np.clip((np.trace(m)-1)*.5,-1,1));a=float(np.arccos(c));s=np.asarray((m[2,1]-m[1,2],m[0,2]-m[2,0],m[1,0]-m[0,1]))
 return .5*s if a<1e-7 else a*s/(2*max(1e-8,np.sin(a)))

root=ET.parse(A/"cumotion_yumi_right_arm/robot.urdf").getroot();lm={}
for j in root.findall("joint"):
 x=j.find("limit")
 if x is not None and "lower" in x.attrib:lm[j.attrib["name"]]=(float(x.attrib["lower"]),float(x.attrib["upper"]))
order=("1","2","7","3","4","5","6");bounds=np.asarray([lm[f"yumi_joint_{n}_r"] for n in order])
solver=LulaKinematicsSolver(str(A/"yumi_lula_right_arm_descriptor.yaml"),str(A/"cumotion_yumi_right_arm/robot.urdf"))
stage=active_stage();base=stage.GetPrimAtPath("/yumi/world/yumi_base_link");m=UsdGeom.Xformable(base).ComputeLocalToWorldTransform(0);qq=m.ExtractRotationQuat();im=qq.GetImaginary()
solver.set_robot_base_pose(np.asarray(m.ExtractTranslation()),np.asarray((qq.GetReal(),im[0],im[1],im[2])))
gp,gr=solver.compute_forward_kinematics("gripper_r_tcp",grasp);gp=np.asarray(gp);gr=np.asarray(gr)

def solve(tp,seed,iters=140):
 q=np.clip(seed.copy(),bounds[:,0],bounds[:,1]);best=None
 for _ in range(iters):
  p,r=solver.compute_forward_kinematics("gripper_r_tcp",q);p=np.asarray(p);r=np.asarray(r);pe=tp-p;oe=rv(gr@r.T);score=float(np.linalg.norm(pe)+.045*np.linalg.norm(oe))
  if best is None or score<best[0]:best=(score,q.copy(),float(np.linalg.norm(pe)),float(np.linalg.norm(oe)))
  if best[2]<.0015 and best[3]<.06:break
  J=np.zeros((6,7));e=1e-4
  for i in range(7):
   h=q.copy();l=q.copy();h[i]+=e;l[i]-=e;ph,rh=solver.compute_forward_kinematics("gripper_r_tcp",h);pl,rl=solver.compute_forward_kinematics("gripper_r_tcp",l)
   J[:3,i]=(np.asarray(ph)-np.asarray(pl))/(2*e);J[3:,i]=rv(np.asarray(rh)@np.asarray(rl).T)/(2*e)
  W=J.copy();W[3:]*=.045;d=W.T@np.linalg.solve(W@W.T+.035**2*np.eye(6),np.r_[pe,.045*oe])
  if np.linalg.norm(d)>.05:d*=.05/np.linalg.norm(d)
  q=np.clip(q+d,bounds[:,0],bounds[:,1])
 return best

backend=CumotionBackend(RobotAssetFactory(R,P/".runtime",cfg).build("empty"),PlanningWorldFactory(stage,task,cfg),cfg);tiny=np.asarray((1e-4,0,0,0,0,0,0))
exit_rows=json.loads((P/".runtime/right_home_exit_candidates.json").read_text())["candidates"]
starts=[(f"home_exit:{i}",np.radians(row["pose_deg"])) for i,row in enumerate(exit_rows[:8])]
valid_starts=[]
for name,q in starts:
 if backend.graph.plan_to_cspace_target(q,q+tiny) is not None:valid_starts.append((name,q))

progress_path=P/".runtime/right_aligned_approach_progress.json"
previous=json.loads(progress_path.read_text()) if progress_path.exists() else {"next_index":0,"tested":[]}
specs=[(dx,dy,dz) for dx in (.05,.08,.11,.14,.18,.22) for dy in (-.04,-.02,0,.02,.04) for dz in (0,.03,.06,.10,.14)]
begin=int(previous["next_index"]); end=min(len(specs),begin+15); results=list(previous["tested"])
for dx,dy,dz in specs[begin:end]:
   target=gp+np.asarray((dx,dy,dz));best=solve(target,grasp)
   row={"offset_m":[dx,dy,dz],"position_error_m":best[2],"orientation_error_rad":best[3]}
   if best[2]>.004 or best[3]>.12:row["reason"]="ik";results.append(row);continue
   q=best[1];row["pose_deg"]=np.degrees(q).tolist()
   if backend.graph.plan_to_cspace_target(q,q+tiny) is None:row["reason"]="endpoint";results.append(row);continue
   ingress=backend.graph.plan_to_cspace_target(q,grasp)
   if ingress is None:row["reason"]="ingress";results.append(row);continue
   bridges=[]
   for start_name,start_q in valid_starts:
    path=backend.graph.plan_to_cspace_target(start_q,q)
    if path is not None:
     samples=np.asarray(path.get_waypoints().numpy(),float);bridges.append({"start":start_name,"cost_rad":joint_length(samples),"samples_deg":np.degrees(samples).tolist()})
   if not bridges:row["reason"]="no_home_side_bridge";results.append(row);continue
   bridge=min(bridges,key=lambda x:x["cost_rad"]);ins=np.asarray(ingress.get_waypoints().numpy(),float)
   row.update({"reason":"passed","bridge":bridge,"ingress_cost_rad":joint_length(ins),"ingress_samples_deg":np.degrees(ins).tolist(),"cost_rad":bridge["cost_rad"]+joint_length(ins)})
   results.append(row)
progress={"next_index":end,"total":len(specs),"tested":results}
progress_path.write_text(json.dumps(progress,indent=2))
passed=sorted((x for x in results if x["reason"]=="passed"),key=lambda x:x["cost_rad"])
out={"passed":bool(passed),"complete":end==len(specs),"next_index":end,"total":len(specs),"valid_start_count":len(valid_starts),"valid_starts":[x[0] for x in valid_starts],"best":passed[0] if passed else None,"tested":results}
path=P/".runtime/right_aligned_approach_search.json";path.write_text(json.dumps(out,indent=2))
CONNECTOR_RESULT={"accepted":True,"output":str(path),"passed":out["passed"],"complete":out["complete"],"next_index":end,"total":len(specs),"valid_start_count":len(valid_starts),"valid_candidate_count":len(passed),"best":out["best"]}
