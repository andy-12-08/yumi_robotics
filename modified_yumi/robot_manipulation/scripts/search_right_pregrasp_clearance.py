"""Build reversible clearance corridors outward from valid pregrasps."""
import json,sys
from pathlib import Path
import cumotion
import numpy as np
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
P=HERE.parent;R=P.parents[1];cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());cfg["max_graph_iterations"]=20
task=load_config(P/"config/bimanual_pick_place.json");backend=CumotionBackend(RobotAssetFactory(R,P/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg);backend.world.world_view.update();ins=cumotion.create_robot_world_inspector(backend.robot.robot_description,backend.world.world_view)
sol=json.loads((P/".runtime/right_pad_centered_grasp.json").read_text());val=json.loads((P/".runtime/right_pad_centered_path_validation.json").read_text());ids=[r["candidate_index"] for r in val["candidate_results"] if r.get("ingress_valid")]
limits=np.radians(np.asarray([[-168.5,168.5],[-143.5,43.5],[-168.5,168.5],[-123.5,80],[-290,290],[-88,138],[-229,229]],float))
def valid(q):return not ins.in_collision_with_obstacle(q) and not ins.in_self_collision(q)
def edge(a,b,res=.012):
 n=max(2,int(np.ceil(np.linalg.norm(b-a)/res))+1);return all(valid(a+t*(b-a)) for t in np.linspace(0,1,n)[1:])
results=[]
for cid in ids:
 rng=np.random.default_rng(92700+cid);q=np.radians(sol["branch_candidates"][cid]["pose_deg"]);clear=float(ins.min_distance_to_obstacle(q));path=[q.copy()];hist=[clear]
 for epoch in range(100):
  scale=max(.009,.045*(1-epoch/120));best=(clear,q)
  for _ in range(300):
   cand=np.clip(q+rng.normal(0,scale,7),limits[:,0],limits[:,1]);d=float(ins.min_distance_to_obstacle(cand))
   if d>best[0] and edge(q,cand):best=(d,cand)
  if best[0]<=clear+5e-6:continue
  clear,q=best;path.append(q.copy());hist.append(clear)
  if clear>=.040:break
 results.append({"candidate_index":cid,"passed":clear>=.015,"start_clearance_m":hist[0],"final_clearance_m":clear,"samples_deg":np.degrees(path).tolist(),"clearance_history_m":hist})
out={"passed":any(r["passed"] for r in results),"results":results};(P/".runtime/right_pregrasp_clearance.json").write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"passed":out["passed"],"results":[{k:v for k,v in r.items() if k not in ("samples_deg","clearance_history_m")} for r in results]}
