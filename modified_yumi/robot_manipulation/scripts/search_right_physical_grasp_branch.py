"""Find a front-entry grasp IK branch valid against full static geometry."""
import importlib, json, sys
from pathlib import Path
import numpy as np

SCRIPTS=Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path: sys.path.insert(0,str(SCRIPTS))
importlib.invalidate_caches()
for name in tuple(sys.modules):
    if name=="cumotion_pipeline" or name.startswith("cumotion_pipeline."): del sys.modules[name]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory

project=SCRIPTS.parent; repo=project.parents[1]
settings=json.loads((project/"config/right_cumotion_pipeline.json").read_text())
task=load_config(project/"config/bimanual_pick_place.json")
ik=json.loads((project/".runtime/right_task_endpoints.json").read_text())
backend=CumotionBackend(RobotAssetFactory(repo,project/".runtime",settings).build("empty"),PlanningWorldFactory(active_stage(),task,settings),settings)
pre=np.radians(settings["fixed_poses_deg"]["pregrasp"])
rows=[]
for index,candidate in enumerate(ik["candidate_summaries"]["grasp"]):
    q=np.radians(candidate["pose_deg"])
    valid=backend.graph.plan_to_cspace_target(q,q+np.asarray([1e-4,0,0,0,0,0,0])) is not None
    path=backend.graph.plan_to_cspace_target(pre,q) if valid else None
    rows.append({"index":index,"pose_deg":candidate["pose_deg"],"valid":valid,"path":path is not None,
                 "cost_rad":None if path is None else float(np.linalg.norm(np.diff(np.asarray(path.get_waypoints().numpy()),axis=0),axis=1).sum())})
viable=[r for r in rows if r["path"]]; viable.sort(key=lambda r:r["cost_rad"])
result={"passed":bool(viable),"best":viable[0] if viable else None,"candidates":rows,"obstacles":backend.obstacles}
out=project/".runtime/right_physical_grasp_branch.json";out.write_text(json.dumps(result,indent=2))
CONNECTOR_RESULT={"accepted":True,"passed":result["passed"],"viable":len(viable),"best":result["best"],"output":str(out)}
