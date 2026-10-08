"""Isolate obstacle groups invalidating the actual fixed right home pose."""
import importlib,json,sys
from pathlib import Path
import numpy as np
S=Path(__file__).resolve().parent
if str(S) not in sys.path:sys.path.insert(0,str(S))
for n in tuple(sys.modules):
 if n=="cumotion_pipeline" or n.startswith("cumotion_pipeline."):del sys.modules[n]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
P=S.parent;R=P.parents[1];base=json.loads((P/"config/right_cumotion_pipeline.json").read_text());task=load_config(P/"config/bimanual_pick_place.json")
assets=RobotAssetFactory(R,P/".runtime",base).build("empty");tiny=np.asarray((1e-4,0,0,0,0,0,0))
poses={"home":np.radians(base["fixed_poses_deg"]["home"]),"home_clear":np.radians(base["fixed_poses_deg"]["home_clear"])}
results={}
for group in ("none","fixture","housing","bin","table","robot_body","left_arm"):
 settings=dict(base);settings["include_obstacle_groups"]=[] if group=="none" else [group]
 backend=CumotionBackend(assets,PlanningWorldFactory(active_stage(),task,settings),settings)
 results[group]={name:backend.graph.plan_to_cspace_target(q,q+tiny) is not None for name,q in poses.items()}
 results[group]["obstacles"]=backend.obstacles
path=P/".runtime/right_initial_group_diagnosis.json";path.write_text(json.dumps(results,indent=2))
CONNECTOR_RESULT={"accepted":True,"output":str(path),"results":results}
