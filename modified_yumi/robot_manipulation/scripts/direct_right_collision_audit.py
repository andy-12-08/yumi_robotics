"""Use cuMotion RobotWorldInspector for authoritative endpoint collision checks."""
import json,sys,cumotion
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
P=HERE.parent;R=P.parents[1];cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());task=load_config(P/"config/bimanual_pick_place.json");backend=CumotionBackend(RobotAssetFactory(R,P/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg)
inspector=cumotion.create_robot_world_inspector(backend.robot.robot_description,backend.world.world_view);backend.world.world_view.update()
from pxr import Usd,UsdGeom,Gf
stage=active_stage();base_matrix=UsdGeom.Xformable(stage.GetPrimAtPath("/yumi/world/yumi_base_link")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
sol=json.loads((P/".runtime/right_pad_centered_grasp.json").read_text());val=json.loads((P/".runtime/right_pad_centered_path_validation.json").read_text());poses={"home":cfg["fixed_poses_deg"]["home"],"home_clear":cfg["fixed_poses_deg"]["home_clear"],"home_exit":json.loads((P/".runtime/right_home_exit_candidates.json").read_text())["candidates"][0]["pose_deg"],"grasp":sol["grasp_pose_deg"]}
for row in (x for x in val["candidate_results"] if x["ingress_valid"]):poses[f"pregrasp_{row['candidate_index']}"]=sol["branch_candidates"][row["candidate_index"]]["pose_deg"]
out={}
for name,deg in poses.items():
 q=np.radians(deg);collisions=[];sphere_positions=inspector.world_collision_sphere_positions(q)
 for si in range(inspector.num_world_collision_spheres()):
  for oi,handle in enumerate(backend.world._all_obstacle_handles):
   distance=float(inspector.distance_to_obstacle(handle,si,q))
   if distance<=1e-9:
    bp=np.asarray(sphere_positions[si],float);wp=base_matrix.Transform(Gf.Vec3d(*bp));collisions.append({"sphere_index":si,"sphere_frame":inspector.world_collision_sphere_frame_name(si),"sphere_center_base_m":bp.tolist(),"sphere_center_world_m":list(wp),"obstacle_index":oi,"obstacle_path":backend.obstacles[oi]})
 out[name]={"world_collision":bool(inspector.in_collision_with_obstacle(q)),"self_collision":bool(inspector.in_self_collision(q)),"minimum_world_distance_m":float(inspector.min_distance_to_obstacle(q)),"self_collision_frames":inspector.frames_in_self_collision(q),"collisions":collisions}
path=P/".runtime/direct_right_collision_audit.json";path.write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),"results":out,"world_sphere_count":inspector.num_world_collision_spheres(),"self_sphere_count":inspector.num_self_collision_spheres()}
