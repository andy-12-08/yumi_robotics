"""Diagnose loaded validity of lift/transport IK endpoints independently."""
import importlib, json, sys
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
p=S.parent;r=p.parents[1];cfg=json.loads((p/"config/right_cumotion_pipeline.json").read_text());cfg["max_graph_iterations"]=3000
task=load_config(p/"config/bimanual_pick_place.json");ik=json.loads((p/".runtime/right_task_endpoints.json").read_text())
b=CumotionBackend(RobotAssetFactory(r,p/".runtime",cfg).build("loaded"),PlanningWorldFactory(active_stage(),task,cfg),cfg)
tiny=np.asarray([1e-4,0,0,0,0,0,0]);rows=[]
tests=[("vertical_lift",ik["fixed_poses_deg"]["lift"])]
tests += [(f"cartesian_lift_{i}",v) for i,v in enumerate(ik.get("vertical_lift_path_deg",[]))]
tests += [(f"transport_{i}",v["pose_deg"]) for i,v in enumerate(ik["candidate_summaries"]["transport_clear"])]
for name,pose in tests:
 q=np.radians(pose);path=b.graph.plan_to_cspace_target(q,q+tiny)
 rows.append({"name":name,"valid":path is not None,"pose_deg":pose})
out={"vertical_lift_valid":rows[0]["valid"],"valid_transport_count":sum(x["valid"] for x in rows[1:]),"rows":rows,"obstacles":b.obstacles}
(p/".runtime/right_loaded_endpoint_diagnosis.json").write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,**{k:v for k,v in out.items() if k not in ("rows","obstacles")}}
