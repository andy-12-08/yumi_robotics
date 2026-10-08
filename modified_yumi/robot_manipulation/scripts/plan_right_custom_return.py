"""Plan the released return from the newly discovered right-bin drop branch."""
import importlib,json,sys
from pathlib import Path
S=Path(__file__).resolve().parent
if str(S) not in sys.path:sys.path.insert(0,str(S))
for n in tuple(sys.modules):
 if n=="cumotion_pipeline" or n.startswith("cumotion_pipeline."):del sys.modules[n]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
p=S.parent;r=p.parents[1];cfg=json.loads((p/"config/right_cumotion_pipeline.json").read_text());cfg["max_graph_iterations"]=8000;cfg["attempts_per_segment"]=4
task=load_config(p/"config/bimanual_pick_place.json");search=json.loads((p/".runtime/right_loaded_clearance_search.json").read_text());start=search["best"]["bridge"]["drop_pose_deg"]
home=cfg["fixed_poses_deg"]["home"];backend=CumotionBackend(RobotAssetFactory(r,p/".runtime",cfg).build("free"),PlanningWorldFactory(active_stage(),task,cfg),cfg)
result,candidates=backend.plan("custom_drop_to_home","free",start,home)
out={"passed":True,"start_deg":start,"home_deg":home,"cost_rad":result.joint_length_rad,"samples_deg":result.samples_deg,"planner":result.planner}
(p/".runtime/right_custom_return.json").write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,**{k:v for k,v in out.items() if k!="samples_deg"}}
