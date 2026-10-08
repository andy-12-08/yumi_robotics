"""Use cuMotion trajectory optimization between validated clearance corridors."""
import json,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
P=HERE.parent;R=P.parents[1];cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());cfg["max_graph_iterations"]=100
task=load_config(P/"config/bimanual_pick_place.json");backend=CumotionBackend(RobotAssetFactory(R,P/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg)
home=json.loads((P/".runtime/right_clearance_exit.json").read_text());pre=json.loads((P/".runtime/right_pregrasp_clearance.json").read_text());solutions=[]
for row in pre["results"]:
 try:
  result,candidates=backend.plan(f"open_bridge_{row['candidate_index']}","empty",home["samples_deg"][-1],row["samples_deg"][-1]);solutions.append({"candidate_index":row["candidate_index"],"planner":result.planner,"cost_rad":result.joint_length_rad,"duration_s":result.duration_s,"samples_deg":result.samples_deg})
 except Exception as exc:pass
solutions.sort(key=lambda x:x["cost_rad"]);out={"passed":bool(solutions),"solutions":solutions,"best":solutions[0] if solutions else None};(P/".runtime/right_open_bridge_optimized.json").write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"passed":out["passed"],"solution_count":len(solutions),"best":None if not solutions else {k:v for k,v in solutions[0].items() if k!="samples_deg"}}
