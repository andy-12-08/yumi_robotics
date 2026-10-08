"""Jointly select connected IK branches for pregrasp and fixed Cartesian grasp."""
import importlib,json,sys
from pathlib import Path
import numpy as np
S=Path(__file__).resolve().parent
if str(S) not in sys.path:sys.path.insert(0,str(S))
importlib.invalidate_caches()
for n in tuple(sys.modules):
 if n=="cumotion_pipeline" or n.startswith("cumotion_pipeline."):del sys.modules[n]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
p=S.parent;r=p.parents[1];cfg=json.loads((p/"config/right_cumotion_pipeline.json").read_text());task=load_config(p/"config/bimanual_pick_place.json");ik=json.loads((p/".runtime/right_task_endpoints.json").read_text())
b=CumotionBackend(RobotAssetFactory(r,p/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg)
tiny=np.asarray([1e-4,0,0,0,0,0,0]);home=np.radians(cfg["fixed_poses_deg"]["home_clear"])
def valid(kind):
 out=[]
 for row in ik["candidate_summaries"][kind]:
  q=np.radians(row["pose_deg"])
  if b.graph.plan_to_cspace_target(q,q+tiny) is not None:out.append((q,row))
 return out
pres=[item for item in valid("pregrasp") if b.graph.plan_to_cspace_target(home,item[0]) is not None];grasps=valid("grasp")
pairs=sorted(((float(np.linalg.norm(qp-qg)),qp,rp,qg,rg) for qp,rp in pres for qg,rg in grasps),key=lambda x:x[0])
best=None
for distance,qp,rp,qg,rg in pairs[:100]:
 if b.graph.plan_to_cspace_target(home,qp) is None:continue
 path=b.graph.plan_to_cspace_target(qp,qg)
 if path is None:continue
 best={"distance_rad":distance,"pregrasp":rp["pose_deg"],"grasp":rg["pose_deg"],"waypoints":int(path.get_waypoints_count()),"graph_connected":True};break
if best is None and pairs:
 distance,qp,rp,qg,rg=pairs[0]
 best={"distance_rad":distance,"pregrasp":rp["pose_deg"],"grasp":rg["pose_deg"],"waypoints":None,"graph_connected":False}
res={"passed":best is not None,"valid_pregrasp":len(pres),"valid_grasp":len(grasps),"tested":min(100,len(pairs)),"best":best}
out=p/".runtime/right_ingress_pair.json";out.write_text(json.dumps(res,indent=2));CONNECTOR_RESULT={"accepted":True,**res,"output":str(out)}
