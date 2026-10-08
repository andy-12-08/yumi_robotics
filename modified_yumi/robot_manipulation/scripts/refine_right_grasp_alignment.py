"""Solve a focused set of right-grasp orientations without blocking the UI."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver
from pxr import Usd, UsdGeom

from bimanual.runtime import active_stage

P = Path(__file__).resolve().parents[1]
R = P.parents[1]
A = R / "initial_yumi/pick_place_single_arm/.runtime"
cfg = json.loads((P / "config/right_cumotion_pipeline.json").read_text())
old = np.asarray(cfg["fixed_poses_deg"]["grasp"], float)
pre = np.asarray(cfg["fixed_poses_deg"]["pregrasp"], float)

def rv(m):
    c=float(np.clip((np.trace(m)-1)*.5,-1,1)); a=float(np.arccos(c))
    s=np.asarray((m[2,1]-m[1,2],m[0,2]-m[2,0],m[1,0]-m[0,1]))
    return .5*s if a<1e-7 else a*s/(2*max(1e-8,np.sin(a)))

root=ET.parse(A/"cumotion_yumi_right_arm/robot.urdf").getroot(); lim={}
for j in root.findall("joint"):
    x=j.find("limit")
    if x is not None and "lower" in x.attrib:lim[j.attrib["name"]]=(float(x.attrib["lower"]),float(x.attrib["upper"]))
order=("1","2","7","3","4","5","6")
bounds=np.asarray([lim[f"yumi_joint_{n}_r"] for n in order])
solver=LulaKinematicsSolver(str(A/"yumi_lula_right_arm_descriptor.yaml"),str(A/"cumotion_yumi_right_arm/robot.urdf"))
stage=active_stage(); base=stage.GetPrimAtPath("/yumi/world/yumi_base_link")
m=UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default()); q0=m.ExtractRotationQuat(); im=q0.GetImaginary()
solver.set_robot_base_pose(np.asarray(m.ExtractTranslation()),np.asarray((q0.GetReal(),im[0],im[1],im[2])))
position,rotation=solver.compute_forward_kinematics("gripper_r_tcp",np.radians(old)); position=np.asarray(position);rotation=np.asarray(rotation)

def ry(deg):
    a=np.radians(deg);c=np.cos(a);s=np.sin(a)
    return np.asarray(((c,0,s),(0,1,0),(-s,0,c)))

def solve(target_r,seed,target_p=None,iters=220):
    desired_position=position if target_p is None else np.asarray(target_p,float)
    q=np.clip(np.radians(seed),bounds[:,0],bounds[:,1]);best=None
    for _ in range(iters):
        p,r=solver.compute_forward_kinematics("gripper_r_tcp",q);p=np.asarray(p);r=np.asarray(r)
        pe=desired_position-p;oe=rv(target_r@r.T);score=float(np.linalg.norm(pe)+.045*np.linalg.norm(oe))
        if best is None or score<best[0]:best=(score,q.copy(),float(np.linalg.norm(pe)),float(np.linalg.norm(oe)))
        if best[2]<.0008 and best[3]<.025:break
        J=np.zeros((6,7));e=1e-4
        for i in range(7):
            h=q.copy();l=q.copy();h[i]+=e;l[i]-=e
            ph,rh=solver.compute_forward_kinematics("gripper_r_tcp",h);pl,rl=solver.compute_forward_kinematics("gripper_r_tcp",l)
            J[:3,i]=(np.asarray(ph)-np.asarray(pl))/(2*e);J[3:,i]=rv(np.asarray(rh)@np.asarray(rl).T)/(2*e)
        W=J.copy();W[3:]*=.045;d=W.T@np.linalg.solve(W@W.T+.025**2*np.eye(6),np.r_[pe,.045*oe])
        if np.linalg.norm(d)>.04:d*=.04/np.linalg.norm(d)
        q=np.clip(q+d,bounds[:,0],bounds[:,1])
    return {"pose_deg":np.degrees(best[1]).tolist(),"position_error_m":best[2],"orientation_error_rad":best[3],"joint_change_from_old_rad":float(np.linalg.norm(best[1]-np.radians(old))),"pregrasp_distance_rad":float(np.linalg.norm(best[1]-np.radians(pre)))}

rows=[]
for angle in (-13.0,-11.2,-9.5,9.5,11.2,13.0):
    row=solve(ry(angle)@rotation,old);row["world_y_correction_deg"]=angle;rows.append(row)
valid=[x for x in rows if x["position_error_m"]<.002 and x["orientation_error_rad"]<.06]
valid.sort(key=lambda x:(abs(abs(x["world_y_correction_deg"])-11.2),x["joint_change_from_old_rad"]))
best=valid[0] if valid else None
if best:
    target_rotation=ry(best["world_y_correction_deg"])@rotation
    pre_position=position+np.asarray((.05,0,0))
    pre_result=solve(target_rotation,best["pose_deg"],target_p=pre_position)
    best["pregrasp_pose_deg"]=pre_result["pose_deg"]
    best["pregrasp_position_error_m"]=pre_result["position_error_m"]
    best["pregrasp_orientation_error_rad"]=pre_result["orientation_error_rad"]
out={"passed":bool(valid),"original_grasp_deg":old.tolist(),"tcp_position_m":position.tolist(),"candidates":rows,"best":best}
path=P/".runtime/right_grasp_alignment_candidates.json";path.write_text(json.dumps(out,indent=2))
CONNECTOR_RESULT={"accepted":True,"output":str(path),"passed":out["passed"],"best":out["best"]}
