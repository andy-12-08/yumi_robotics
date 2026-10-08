"""Isolate obstacle groups rejecting the new pad-centered pregrasps."""
import json,sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
P=HERE.parent;R=P.parents[1];base=json.loads((P/"config/right_cumotion_pipeline.json").read_text());base["max_graph_iterations"]=500
task=load_config(P/"config/bimanual_pick_place.json");sol=json.loads((P/".runtime/right_pad_centered_grasp.json").read_text());candidates=[sol["pregrasp_candidates"][i] for i in (0,13,31,49,62)];tiny=np.asarray((0,1e-4,0,0,0,0,0))
groups=("fixture","housing","bin","table","robot_body","left_arm");cases={"none":[],"all":list(groups)};cases.update({g:[g] for g in groups});cases.update({f"all_except_{g}":[x for x in groups if x!=g] for g in groups})
results={}
for name,enabled in cases.items():
 cfg=dict(base);cfg["include_obstacle_groups"]=enabled;backend=CumotionBackend(RobotAssetFactory(R,P/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg)
 results[name]=[backend.graph.plan_to_cspace_target(np.radians(c["pose_deg"]),np.radians(c["pose_deg"])+tiny) is not None for c in candidates]
out={"offsets":[c["offset_m"] for c in candidates],"results":results};path=P/".runtime/right_pad_centered_pregrasp_groups.json";path.write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),**out}
