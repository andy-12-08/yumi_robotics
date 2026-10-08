"""Select table-safe loaded IK branches for each fixed Cartesian endpoint."""
import importlib,json,sys
from pathlib import Path
import numpy as np
SCRIPTS=Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path:sys.path.insert(0,str(SCRIPTS))
importlib.invalidate_caches()
for name in tuple(sys.modules):
 if name=="cumotion_pipeline" or name.startswith("cumotion_pipeline."):del sys.modules[name]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
project=SCRIPTS.parent;repo=project.parents[1]
settings=json.loads((project/"config/right_cumotion_pipeline.json").read_text());task=load_config(project/"config/bimanual_pick_place.json")
ik=json.loads((project/".runtime/right_task_endpoints.json").read_text())
backend=CumotionBackend(RobotAssetFactory(repo,project/".runtime",settings).build("loaded"),PlanningWorldFactory(active_stage(),task,settings),settings)
result={}
for endpoint in ("lift","transport_clear","carry","lowered_drop"):
 rows=[]
 for candidate in ik["candidate_summaries"][endpoint]:
  q=np.radians(candidate["pose_deg"]);valid=backend.graph.plan_to_cspace_target(q,q+np.asarray([1e-4,0,0,0,0,0,0])) is not None
  if valid:rows.append(candidate)
 reference=np.radians(settings["fixed_poses_deg"][endpoint])
 rows.sort(key=lambda row:float(np.linalg.norm(np.radians(row["pose_deg"])-reference)))
 result[endpoint]=rows[:8]
out=project/".runtime/right_loaded_branch_search.json";out.write_text(json.dumps(result,indent=2))
chains=[]
for lift in result["lift"]:
 for transport in result["transport_clear"]:
  ql,qt=np.radians(lift["pose_deg"]),np.radians(transport["pose_deg"])
  p1=backend.graph.plan_to_cspace_target(ql,qt)
  if p1 is None:continue
  for carry in result["carry"]:
   qc=np.radians(carry["pose_deg"]);p2=backend.graph.plan_to_cspace_target(qt,qc)
   if p2 is None:continue
   for drop in result["lowered_drop"]:
    qd=np.radians(drop["pose_deg"]);p3=backend.graph.plan_to_cspace_target(qc,qd)
    if p3 is None:continue
    cost=sum(float(np.linalg.norm(np.diff(np.asarray(p.get_waypoints().numpy()),axis=0),axis=1).sum()) for p in (p1,p2,p3))
    chains.append({"cost_rad":cost,"lift":lift["pose_deg"],"transport_clear":transport["pose_deg"],"carry":carry["pose_deg"],"lowered_drop":drop["pose_deg"]})
    if chains:break
   if chains:break
  if chains:break
 if chains:break
chains.sort(key=lambda row:row["cost_rad"]);result["best_chain"]=chains[0] if chains else None
out=project/".runtime/right_loaded_branch_search.json";out.write_text(json.dumps(result,indent=2))
CONNECTOR_RESULT={"accepted":True,"counts":{k:len(result[k]) for k in ("lift","transport_clear","carry","lowered_drop")},"chain_found":bool(chains),"output":str(out)}
