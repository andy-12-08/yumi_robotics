"""Plan around the isolated table blocker, then validate in the full loaded world."""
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
from cumotion_pipeline.backend import CumotionBackend,joint_length
from cumotion_pipeline.world import PlanningWorldFactory
p=S.parent;r=p.parents[1];base=json.loads((p/"config/right_cumotion_pipeline.json").read_text());task=load_config(p/"config/bimanual_pick_place.json")
ik=json.loads((p/".runtime/right_task_endpoints.json").read_text());clear=json.loads((p/".runtime/right_loaded_clearance_search.json").read_text())
start=np.radians(clear["tested"][0]["poses_deg"][-1]);goal=np.radians(ik["candidate_summaries"]["transport_clear"][13]["pose_deg"])
table_settings=dict(base);table_settings["include_obstacle_groups"]=["table"];table_settings["max_graph_iterations"]=8000
assets=RobotAssetFactory(r,p/".runtime",base).build("loaded");stage=active_stage()
table=CumotionBackend(assets,PlanningWorldFactory(stage,task,table_settings),table_settings)
path=None
for _ in range(6):
 path=table.graph.plan_to_cspace_target(start,goal)
 if path is not None:break
result={"passed":False,"reason":"no_table_path"}
if path is not None:
 raw=np.asarray(path.get_waypoints().numpy(),float)
 full=CumotionBackend(assets,PlanningWorldFactory(stage,task,base),base);tiny=np.asarray((1e-4,0,0,0,0,0,0));dense=[];bad=None
 for i in range(len(raw)-1):
  count=max(2,int(np.ceil(np.linalg.norm(raw[i+1]-raw[i])/.025))+1)
  for q in [raw[i]+t*(raw[i+1]-raw[i]) for t in np.linspace(0,1,count)[:-1]]:
   if full.graph.plan_to_cspace_target(q,q+tiny) is None:bad=len(dense);break
   dense.append(q)
  if bad is not None:break
 if bad is None:
  dense.append(raw[-1]);result={"passed":True,"cost_rad":joint_length(raw),"waypoints_deg":np.degrees(raw).tolist(),"samples_deg":np.degrees(dense).tolist()}
 else:result={"passed":False,"reason":"full_world_rejected","bad_sample":bad,"table_waypoints":len(raw)}
(p/".runtime/right_table_bridge.json").write_text(json.dumps(result,indent=2));CONNECTOR_RESULT={"accepted":True,**{k:v for k,v in result.items() if k not in ("waypoints_deg","samples_deg")}}
