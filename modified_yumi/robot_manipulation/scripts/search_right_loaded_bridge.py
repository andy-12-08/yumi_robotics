"""Find a loaded collision-free bridge from the physical vertical lift."""
import importlib, json, sys
from pathlib import Path
import numpy as np

S = Path(__file__).resolve().parent
if str(S) not in sys.path: sys.path.insert(0, str(S))
for name in tuple(sys.modules):
    if name == "cumotion_pipeline" or name.startswith("cumotion_pipeline."):
        del sys.modules[name]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory

project = S.parent; repo = project.parents[1]
settings = json.loads((project / "config/right_cumotion_pipeline.json").read_text())
settings["max_graph_iterations"] = 3000
task = load_config(project / "config/bimanual_pick_place.json")
ik = json.loads((project / ".runtime/right_task_endpoints.json").read_text())
backend = CumotionBackend(RobotAssetFactory(repo, project / ".runtime", settings).build("loaded"), PlanningWorldFactory(active_stage(), task, settings), settings)
tiny=np.asarray([1e-4,0,0,0,0,0,0]);rows=[]
lifts=[];transports=[]
for i,pose in enumerate(ik.get("vertical_lift_path_deg",[])):
 q=np.radians(pose)
 if backend.graph.plan_to_cspace_target(q,q+tiny) is not None:lifts.append((f"cart_{i}",np.asarray(pose,float)))
for i,c in enumerate(ik["candidate_summaries"]["lift"]):
 q=np.radians(c["pose_deg"])
 if backend.graph.plan_to_cspace_target(q,q+tiny) is not None:lifts.append((i,np.asarray(c["pose_deg"],float)))
for i,c in enumerate(ik["candidate_summaries"]["transport_clear"]):
 q=np.radians(c["pose_deg"])
 if backend.graph.plan_to_cspace_target(q,q+tiny) is not None:transports.append((i,np.asarray(c["pose_deg"],float)))
pairs=sorted(((float(np.linalg.norm(np.radians(l-t))),li,l,ti,t) for li,l in lifts for ti,t in transports),key=lambda x:(0 if isinstance(x[1],str) else 1,x[0]))
for distance,li,start,ti,goal in pairs:
    try:
        result, candidates = backend.plan(f"loaded_bridge_l{li}_t{ti}", "loaded", start, goal)
    except Exception as error:
        rows.append({"lift_index":li,"transport_index":ti,"distance_rad":distance,"passed":False,"error":repr(error)})
        continue
    rows.append({"lift_index":li,"transport_index":ti,"distance_rad":distance,"passed":True,"lift_pose_deg":start.tolist(),"pose_deg":goal.tolist(),"cost_rad":result.joint_length_rad,"samples_deg":result.samples_deg})
    break
out = {"passed":any(r["passed"] for r in rows),"valid_lifts":len(lifts),"valid_transports":len(transports),"best":next((r for r in rows if r["passed"]),None),"tested":rows}
(project / ".runtime/right_loaded_bridge.json").write_text(json.dumps(out, indent=2))
CONNECTOR_RESULT = {"accepted": True, "passed": out["passed"], "best": out["best"] and {k:v for k,v in out["best"].items() if k != "samples_deg"}}
