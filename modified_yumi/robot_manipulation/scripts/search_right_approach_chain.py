"""Find home -> outside approach -> front pregrasp -> grasp IK chain."""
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
b=CumotionBackend(RobotAssetFactory(r,p/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg);tiny=np.asarray([1e-4,0,0,0,0,0,0]);home=np.radians(cfg["fixed_poses_deg"]["home_clear"])
def valid(name):
 out=[]
 for row in ik["candidate_summaries"][name]:
  q=np.radians(row["pose_deg"])
  if b.graph.plan_to_cspace_target(q,q+tiny) is not None:out.append((q,row))
 return out
approaches=valid("approach_clear");pres=valid("pregrasp");grasps=valid("grasp");best=None;home_links=0;pre_links=0
for qa,ra in sorted(approaches,key=lambda x:np.linalg.norm(x[0]-home)):
 pa=b.graph.plan_to_cspace_target(home,qa)
 if pa is None:continue
 home_links+=1
 for qp,rp in sorted(pres,key=lambda x:np.linalg.norm(x[0]-qa)):
  pp=b.graph.plan_to_cspace_target(qa,qp)
  if pp is None:continue
  pre_links+=1
  qg,rg=min(grasps,key=lambda x:np.linalg.norm(x[0]-qp))
  best={"approach_clear":ra["pose_deg"],"pregrasp":rp["pose_deg"],"grasp":rg["pose_deg"],"ingress_joint_distance_rad":float(np.linalg.norm(qg-qp))};break
 if best:break
res={"passed":best is not None,"counts":{"approach":len(approaches),"pregrasp":len(pres),"grasp":len(grasps),"home_links":home_links,"pre_links":pre_links},"best":best};out=p/".runtime/right_approach_chain.json";out.write_text(json.dumps(res,indent=2));CONNECTOR_RESULT={"accepted":True,**res,"output":str(out)}
