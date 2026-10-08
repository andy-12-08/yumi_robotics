"""Search a two-stage full-world bridge to collision-valid pad-centered pregrasps."""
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
P=HERE.parent;R=P.parents[1];cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());cfg["max_graph_iterations"]=1000
task=load_config(P/"config/bimanual_pick_place.json");backend=CumotionBackend(RobotAssetFactory(R,P/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg);tiny=np.asarray((0,1e-4,0,0,0,0,0))
validation=json.loads((P/".runtime/right_pad_centered_path_validation.json").read_text());sol=json.loads((P/".runtime/right_pad_centered_grasp.json").read_text())
goals=[]
for row in validation["candidate_results"]:
 if row["ingress_valid"]:goals.append((row["candidate_index"],np.radians(sol["branch_candidates"][row["candidate_index"]]["pose_deg"]),row["ingress_samples_deg"]))
exits=json.loads((P/".runtime/right_home_exit_candidates.json").read_text())["candidates"][:4]
nodes=[]
for name,deg in cfg["fixed_poses_deg"].items():nodes.append((f"fixed:{name}",np.radians(deg)))
clearance=json.loads((P/".runtime/right_loaded_clearance_search.json").read_text())
if clearance.get("passed"):
 for i,row in enumerate(clearance["best"].get("poses_deg",[])):nodes.append((f"clearance:{i}",np.radians(row)))
 bridge=clearance["best"].get("bridge",{}).get("samples_deg",[])
 for i in range(0,len(bridge),max(1,len(bridge)//8)):nodes.append((f"loaded_bridge:{i}",np.radians(bridge[i])))
# Deduplicate and retain only configurations valid in the complete current world.
valid=[]
for name,q in nodes:
 if any(np.linalg.norm(q-v[1])<.03 for v in valid):continue
 if backend.graph.plan_to_cspace_target(q,q+tiny) is not None:valid.append((name,q))
solutions=[]
for ei,e in enumerate(exits):
 start=np.radians(e["pose_deg"])
 for name,node in valid:
  first=backend.graph.plan_to_cspace_target(start,node)
  if first is None:continue
  a=np.asarray(first.get_waypoints().numpy(),float)
  for gi,goal,ingress_samples in goals:
   second=backend.graph.plan_to_cspace_target(node,goal)
   if second is None:continue
   b=np.asarray(second.get_waypoints().numpy(),float);cost=e["cost_rad"]+joint_length(a)+joint_length(b)+joint_length(np.radians(ingress_samples))
   solutions.append({"exit_index":ei,"exit_pose_deg":e["pose_deg"],"node":name,"candidate_index":gi,"pregrasp_pose_deg":np.degrees(goal).tolist(),"home_to_node_deg":np.degrees(a).tolist(),"node_to_pregrasp_deg":np.degrees(b).tolist(),"ingress_samples_deg":ingress_samples,"cost_rad":cost})
solutions.sort(key=lambda x:x["cost_rad"])
out={"passed":bool(solutions),"valid_node_count":len(valid),"valid_nodes":[x[0] for x in valid],"solution_count":len(solutions),"best":solutions[0] if solutions else None};path=P/".runtime/right_pad_centered_bridge.json";path.write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),**{k:v for k,v in out.items() if k!="best"},"best":out["best"]}
