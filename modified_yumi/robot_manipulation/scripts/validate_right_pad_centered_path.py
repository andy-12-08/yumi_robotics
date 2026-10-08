"""Validate the pad-centered right grasp and search home-side connections."""
import json,sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend,joint_length
from cumotion_pipeline.world import PlanningWorldFactory
P=HERE.parent;R=P.parents[1];cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());cfg["max_graph_iterations"]=1500
task=load_config(P/"config/bimanual_pick_place.json");sol=json.loads((P/".runtime/right_pad_centered_grasp.json").read_text());grasp=np.radians(sol["grasp_pose_deg"])
backend=CumotionBackend(RobotAssetFactory(R,P/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg);tiny=np.asarray((0,1e-4,0,0,0,0,0))
grasp_valid=backend.graph.plan_to_cspace_target(grasp,grasp+tiny) is not None
exits=json.loads((P/".runtime/right_home_exit_candidates.json").read_text())["candidates"][:8];connections=[];candidate_results=[]
for ci,candidate in enumerate(sol["branch_candidates"]):
 pre=np.radians(candidate["pose_deg"]);pre_valid=backend.graph.plan_to_cspace_target(pre,pre+tiny) is not None
 ingress=backend.graph.plan_to_cspace_target(pre,grasp) if pre_valid else None
 row={"candidate_index":ci,"offset_m":candidate["offset_m"],"pregrasp_valid":pre_valid,"ingress_valid":ingress is not None}
 if ingress is not None:
  row["ingress_samples_deg"]=np.degrees(np.asarray(ingress.get_waypoints().numpy(),float)).tolist()
  for i,exit_row in enumerate(exits):
   path=backend.graph.plan_to_cspace_target(np.radians(exit_row["pose_deg"]),pre)
   if path is not None:
    wp=np.asarray(path.get_waypoints().numpy(),float);connections.append({"candidate_index":ci,"offset_m":candidate["offset_m"],"pregrasp_pose_deg":candidate["pose_deg"],"ingress_samples_deg":row["ingress_samples_deg"],"exit_index":i,"exit_pose_deg":exit_row["pose_deg"],"cost_rad":exit_row["cost_rad"]+joint_length(wp)+joint_length(np.radians(row["ingress_samples_deg"])),"samples_deg":np.degrees(wp).tolist()})
 candidate_results.append(row)
connections.sort(key=lambda x:x["cost_rad"])
out={"passed":grasp_valid and bool(connections),"grasp_valid":grasp_valid,"candidate_results":candidate_results,"connections":connections,"best":connections[0] if connections else None}
path=P/".runtime/right_pad_centered_path_validation.json";path.write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),"passed":out["passed"],"grasp_valid":grasp_valid,"candidate_count":len(candidate_results),"valid_pregrasp_count":sum(r["pregrasp_valid"] for r in candidate_results),"valid_ingress_count":sum(r["ingress_valid"] for r in candidate_results),"connection_count":len(connections),"best":out["best"]}
