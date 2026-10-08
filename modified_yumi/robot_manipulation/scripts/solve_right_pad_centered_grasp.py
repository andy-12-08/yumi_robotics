"""Solve a front grasp from physical pad geometry and the active chip proxy."""
import json, sys, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver

HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.runtime import active_stage

P=HERE.parent; R=P.parents[1]; A=R/"initial_yumi/pick_place_single_arm/.runtime"
cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text()); old=np.asarray(cfg["fixed_poses_deg"]["grasp"],float)
root=ET.parse(A/"cumotion_yumi_right_arm/robot.urdf").getroot(); lim={}
for j in root.findall("joint"):
 x=j.find("limit")
 if x is not None and "lower" in x.attrib:lim[j.attrib["name"]]=(float(x.attrib["lower"]),float(x.attrib["upper"]))
order=("1","2","7","3","4","5","6"); bounds=np.asarray([lim[f"yumi_joint_{n}_r"] for n in order])
solver=LulaKinematicsSolver(str(A/"yumi_lula_right_arm_descriptor.yaml"),str(A/"cumotion_yumi_right_arm/robot.urdf"))
stage=active_stage();base=stage.GetPrimAtPath("/yumi/world/yumi_base_link");m=UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default());bq=m.ExtractRotationQuat();im=bq.GetImaginary()
solver.set_robot_base_pose(np.asarray(m.ExtractTranslation()),np.asarray((bq.GetReal(),im[0],im[1],im[2])))

def rv(M):
 c=float(np.clip((np.trace(M)-1)*.5,-1,1));a=float(np.arccos(c));s=np.asarray((M[2,1]-M[1,2],M[0,2]-M[2,0],M[1,0]-M[0,1]))
 return .5*s if a<1e-7 else a*s/(2*max(1e-8,np.sin(a)))
def align(a,b):
 a=a/np.linalg.norm(a);b=b/np.linalg.norm(b);v=np.cross(a,b);s=np.linalg.norm(v);c=float(np.dot(a,b))
 if s<1e-9:return np.eye(3) if c>0 else np.diag((-1,1,-1))
 K=np.asarray(((0,-v[2],v[1]),(v[2],0,-v[0]),(-v[1],v[0],0)))
 return np.eye(3)+K+K@K*((1-c)/(s*s))
def solve(tp,tr,seed,iters=300):
 q=np.clip(np.radians(seed),bounds[:,0],bounds[:,1]);best=None
 for _ in range(iters):
  p,rot=solver.compute_forward_kinematics("gripper_r_tcp",q);p=np.asarray(p);rot=np.asarray(rot);pe=tp-p;oe=rv(tr@rot.T);score=float(np.linalg.norm(pe)+.05*np.linalg.norm(oe))
  if best is None or score<best[0]:best=(score,q.copy(),float(np.linalg.norm(pe)),float(np.linalg.norm(oe)))
  if best[2]<.0005 and best[3]<.012:break
  J=np.zeros((6,7));e=1e-4
  for i in range(7):
   hi=q.copy();lo=q.copy();hi[i]+=e;lo[i]-=e;ph,rh=solver.compute_forward_kinematics("gripper_r_tcp",hi);pl,rl=solver.compute_forward_kinematics("gripper_r_tcp",lo)
   J[:3,i]=(np.asarray(ph)-np.asarray(pl))/(2*e);J[3:,i]=rv(np.asarray(rh)@np.asarray(rl).T)/(2*e)
  W=J.copy();W[3:]*=.05;dq=W.T@np.linalg.solve(W@W.T+.02**2*np.eye(6),np.r_[pe,.05*oe])
  if np.linalg.norm(dq)>.05:dq*=.05/np.linalg.norm(dq)
  q=np.clip(q+dq,bounds[:,0],bounds[:,1])
 return best

old_p,old_R=solver.compute_forward_kinematics("gripper_r_tcp",np.radians(old));old_R=np.asarray(old_R)
# At ~11 mm/jaw contact, pad centers differ by 22 mm along jaw travel and
# retain a measured 13 mm fixed lateral offset. Their symmetric midpoint is
# 52.156 mm beyond the TCP.
local_mid=np.asarray((0.,0.,-.0521560955));local_close=np.asarray((.022,.013,0.));world_close=old_R@local_close
target_R=align(world_close,np.asarray((0.,0.,1.)))@old_R
proxy_path="/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__RaspberryPi_Fixturev31_gNvJ/tn__PI_HOUSING_05_26_211_xc0/Body1/dynamic_collision_proxy"
proxy_prim=stage.GetPrimAtPath(proxy_path);proxy=np.asarray(UsdGeom.Xformable(proxy_prim).ComputeLocalToWorldTransform(0).ExtractTranslation())
# Insert only 4 mm past the proxy's front face, matching the reference edge grasp.
desired_mid=np.asarray((proxy[0]-.0125+.004,proxy[1],proxy[2]));grasp_p=desired_mid-target_R@local_mid
seeds=[old,cfg["fixed_poses_deg"]["pregrasp"],json.loads((P/".runtime/right_grasp_alignment_candidates.json").read_text())["best"]["pose_deg"]]
solutions=[]
for seed in seeds:
 b=solve(grasp_p,target_R,seed)
 solutions.append(b)
best=min(solutions,key=lambda x:(x[2]+.05*x[3],np.linalg.norm(x[1]-np.radians(old))))
grasp_deg=np.degrees(best[1]).tolist()
pre_p=grasp_p-np.asarray((.060,0,0));pb=solve(pre_p,target_R,grasp_deg);pre_deg=np.degrees(pb[1]).tolist()
pregrasp_candidates=[]
for dx in (.020,.030,.040,.050,.060,.080,.100):
 for dy in (-.010,0.,.010):
  for dz in (0.,.030,.060):
   tp=grasp_p+np.asarray((-dx,dy,dz));choice=solve(tp,target_R,grasp_deg,iters=140)
   if choice[2]<.002 and choice[3]<.05:pregrasp_candidates.append({"offset_m":[-dx,dy,dz],"pose_deg":np.degrees(choice[1]).tolist(),"position_error_m":choice[2],"orientation_error_rad":choice[3]})
branch_candidates=[];rng=np.random.default_rng(250925)
home_exits=json.loads((P/".runtime/right_home_exit_candidates.json").read_text())["candidates"][:8]
base_seeds=[np.asarray(x["pose_deg"],float) for x in home_exits]+[old,np.asarray(grasp_deg),np.asarray(pre_deg)]
branch_offsets=((-0.025,0.,0.),(-0.040,0.,0.),(-0.050,0.,.030),(-0.070,0.,.050),(-0.090,0.,.070),(-0.060,-.025,.035),(-0.060,.025,.035))
for offset in branch_offsets:
 tp=grasp_p+np.asarray(offset)
 seeds=list(base_seeds)
 for _ in range(55):
  anchor=base_seeds[int(rng.integers(len(base_seeds)))];seeds.append(anchor+rng.normal(0.,np.asarray((35,25,35,45,55,45,60)),7))
 rows=[]
 for seed in seeds:
  choice=solve(tp,target_R,seed,iters=120)
  if choice[2]<.002 and choice[3]<.05:
   deg=np.degrees(choice[1]);
   if not any(np.linalg.norm(deg-np.asarray(r["pose_deg"]))<2. for r in rows):rows.append({"offset_m":list(offset),"pose_deg":deg.tolist(),"position_error_m":choice[2],"orientation_error_rad":choice[3]})
 branch_candidates.extend(rows)

def geometry(q):
 p,rot=solver.compute_forward_kinematics("gripper_r_tcp",q);p=np.asarray(p);rot=np.asarray(rot);mid=p+rot@local_mid;axis=rot@local_close;axis/=np.linalg.norm(axis)
 return {"tcp_m":p.tolist(),"pad_midpoint_m":mid.tolist(),"midpoint_error_m":(mid-desired_mid).tolist(),"closing_axis":axis.tolist(),"vertical_axis_error_deg":float(np.degrees(np.arccos(np.clip(abs(axis[2]),-1,1))))}
out={"passed":best[2]<.001 and best[3]<.03 and pb[2]<.001 and pb[3]<.03,"desired_pad_midpoint_m":desired_mid.tolist(),"chip_proxy_center_m":proxy.tolist(),"grasp_pose_deg":grasp_deg,"pregrasp_pose_deg":pre_deg,"grasp_position_error_m":best[2],"grasp_orientation_error_rad":best[3],"pregrasp_position_error_m":pb[2],"pregrasp_orientation_error_rad":pb[3],"grasp_geometry":geometry(best[1]),"pregrasp_geometry":geometry(pb[1]),"pregrasp_candidates":pregrasp_candidates,"branch_candidates":branch_candidates}
path=P/".runtime/right_pad_centered_grasp.json";path.write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),**out}
