"""Validate the refined physical right grasp in the cuMotion world."""
import importlib, json, sys
from pathlib import Path
import numpy as np

S=Path(__file__).resolve().parent
if str(S) not in sys.path:sys.path.insert(0,str(S))
for name in tuple(sys.modules):
    if name=="cumotion_pipeline" or name.startswith("cumotion_pipeline."):del sys.modules[name]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend, joint_length
from cumotion_pipeline.world import PlanningWorldFactory

P=S.parent;R=P.parents[1]
cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text())
cfg["max_graph_iterations"]=5000
cfg["attempts_per_segment"]=8
task=load_config(P/"config/bimanual_pick_place.json")
refined=json.loads((P/".runtime/right_grasp_alignment_candidates.json").read_text())["best"]
pre=np.radians(refined["pregrasp_pose_deg"]);goal=np.radians(refined["pose_deg"])
home_clear=np.radians(cfg["fixed_poses_deg"]["home_clear"])
old_pre=np.radians(cfg["fixed_poses_deg"]["pregrasp"])
approach_clear=np.radians(cfg["fixed_poses_deg"]["approach_clear"])
backend=CumotionBackend(RobotAssetFactory(R,P/".runtime",cfg).build("empty"),PlanningWorldFactory(active_stage(),task,cfg),cfg)
tiny=np.asarray((1e-4,0,0,0,0,0,0),float)
endpoint=backend.graph.plan_to_cspace_target(goal,goal+tiny)
pre_endpoint=backend.graph.plan_to_cspace_target(pre,pre+tiny)
edge=backend.graph.plan_to_cspace_target(pre,goal)
approach=backend.graph.plan_to_cspace_target(home_clear,pre)
old_approach=backend.graph.plan_to_cspace_target(home_clear,old_pre)
alignment=backend.graph.plan_to_cspace_target(old_pre,pre)
home_to_clear=backend.graph.plan_to_cspace_target(home_clear,approach_clear)
clear_to_pre=backend.graph.plan_to_cspace_target(approach_clear,pre)
legacy=json.loads((P/".runtime/right_cumotion_plan.json").read_text())
legacy_approach=[]
for segment in legacy.get("selected_segments",[]):
    if segment.get("name") in ("leave_joint_limit","home_to_approach_clear"):
        legacy_approach.extend(segment["samples_deg"] if not legacy_approach else segment["samples_deg"][1:])
legacy_bridge=None
for index in range(len(legacy_approach)-1,-1,-max(1,len(legacy_approach)//25)):
    trial=backend.graph.plan_to_cspace_target(np.radians(legacy_approach[index]),pre)
    if trial is not None:
        legacy_bridge={"index":index,"start_deg":legacy_approach[index],"samples_deg":np.degrees(np.asarray(trial.get_waypoints().numpy(),float)).tolist()}
        break
samples=[] if edge is None else np.asarray(edge.get_waypoints().numpy(),float)
chain_valid=(approach is not None) or (old_approach is not None and alignment is not None) or (home_to_clear is not None and clear_to_pre is not None) or legacy_bridge is not None
out={"passed":endpoint is not None and pre_endpoint is not None and edge is not None and chain_valid,"endpoint_valid":endpoint is not None,
     "pregrasp_endpoint_valid":pre_endpoint is not None,"edge_valid":edge is not None,
     "approach_valid":approach is not None,"old_approach_valid":old_approach is not None,"alignment_edge_valid":alignment is not None,
     "home_to_clear_valid":home_to_clear is not None,"clear_to_pre_valid":clear_to_pre is not None,
     "legacy_bridge":legacy_bridge,
     "pregrasp_pose_deg":refined["pregrasp_pose_deg"],
     "grasp_pose_deg":refined["pose_deg"],"edge_cost_rad":None if edge is None else joint_length(samples),
     "samples_deg":np.degrees(samples).tolist() if edge is not None else []}
path=P/".runtime/right_aligned_grasp_validation.json";path.write_text(json.dumps(out,indent=2))
CONNECTOR_RESULT={"accepted":True,"output":str(path),**{k:v for k,v in out.items() if k!="samples_deg"}}
