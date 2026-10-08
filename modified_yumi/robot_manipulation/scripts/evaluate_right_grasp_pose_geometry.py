"""Predict right pad geometry at old/refined grasps from the live rigid calibration."""
import json, sys
from pathlib import Path
import numpy as np
from pxr import UsdGeom
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver

HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.runtime import active_stage

PROJECT=HERE.parent; REPO=PROJECT.parents[1]; ASSETS=REPO/"initial_yumi/pick_place_single_arm/.runtime"
stage=active_stage(); order=("1","2","7","3","4","5","6")
q=np.radians([float(stage.GetPrimAtPath(f"/yumi/joints/yumi_joint_{n}_r").GetAttribute("state:angular:physics:position").Get()) for n in order])
solver=LulaKinematicsSolver(str(ASSETS/"yumi_lula_right_arm_descriptor.yaml"),str(ASSETS/"cumotion_yumi_right_arm/robot.urdf"))
base=stage.GetPrimAtPath("/yumi/world/yumi_base_link"); m=UsdGeom.Xformable(base).ComputeLocalToWorldTransform(0); quat=m.ExtractRotationQuat(); im=quat.GetImaginary()
solver.set_robot_base_pose(np.asarray(m.ExtractTranslation()),np.asarray((quat.GetReal(),im[0],im[1],im[2])))

def center(path):
    matrix=UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(0)
    return np.asarray(matrix.ExtractTranslation(),float)

live_p,live_R=solver.compute_forward_kinematics("gripper_r_tcp",q); live_p=np.asarray(live_p); live_R=np.asarray(live_R)
pads=np.asarray([center("/yumi/gripper_r_finger_l/flat_grasp_pad"),center("/yumi/gripper_r_finger_r/flat_grasp_pad")])
local=(live_R.T@(pads-live_p).T).T
proxy=center("/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__RaspberryPi_Fixturev31_gNvJ/tn__PI_HOUSING_05_26_211_xc0/Body1/dynamic_collision_proxy")
cfg=json.loads((PROJECT/"config/right_cumotion_pipeline.json").read_text())
aligned=json.loads((PROJECT/".runtime/right_grasp_alignment_candidates.json").read_text())["best"]
poses={"old":cfg["fixed_poses_deg"]["grasp"],"aligned":aligned["pose_deg"]}
results={}
for name,deg in poses.items():
    p,R=solver.compute_forward_kinematics("gripper_r_tcp",np.radians(deg));p=np.asarray(p);R=np.asarray(R)
    predicted=(R@local.T).T+p; midpoint=predicted.mean(axis=0); axis=predicted[0]-predicted[1]; axis/=np.linalg.norm(axis)
    results[name]={"pose_deg":deg,"pads_m":predicted.tolist(),"midpoint_m":midpoint.tolist(),"midpoint_error_m":(midpoint-proxy).tolist(),"midpoint_error_norm_m":float(np.linalg.norm(midpoint-proxy)),"closing_axis":axis.tolist(),"vertical_axis_error_deg":float(np.degrees(np.arccos(np.clip(abs(axis[2]),-1,1))))}
out={"live_joint_deg":np.degrees(q).tolist(),"live_tcp_m":live_p.tolist(),"live_pad_local_m":local.tolist(),"chip_proxy_center_m":proxy.tolist(),"results":results}
path=PROJECT/".runtime/right_grasp_pose_geometry_comparison.json";path.write_text(json.dumps(out,indent=2))
CONNECTOR_RESULT={"accepted":True,"output":str(path),**out}
