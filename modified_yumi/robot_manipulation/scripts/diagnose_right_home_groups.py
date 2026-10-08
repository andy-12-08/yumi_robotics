"""Identify which planning obstacle group conflicts with fixed right home."""
import importlib, json, sys
from pathlib import Path
import numpy as np

SCRIPTS = Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path: sys.path.insert(0, str(SCRIPTS))
importlib.invalidate_caches()
for module_name in tuple(sys.modules):
    if module_name == "cumotion_pipeline" or module_name.startswith("cumotion_pipeline."):
        del sys.modules[module_name]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory

project = SCRIPTS.parent
repo = project.parents[1]
base = json.loads((project / "config/right_cumotion_pipeline.json").read_text())
task = load_config(project / "config/bimanual_pick_place.json")
assets = RobotAssetFactory(repo, project / ".runtime", base).build("loaded")
endpoints = json.loads((project / ".runtime/right_task_endpoints.json").read_text())
clearance = json.loads((project / ".runtime/right_loaded_clearance_search.json").read_text())
q0 = np.radians(clearance["tested"][0]["poses_deg"][-1])
q1 = np.radians(endpoints["candidate_summaries"]["transport_clear"][13]["pose_deg"])
q = q0 + (16.0 / 80.0) * (q1 - q0)
results = {}
for group in ("none", "fixture", "housing", "bin", "table", "robot_body", "left_arm"):
    settings = dict(base)
    settings["include_obstacle_groups"] = [] if group == "none" else [group]
    backend = CumotionBackend(assets, PlanningWorldFactory(active_stage(), task, settings), settings)
    path = backend.graph.plan_to_cspace_target(q, q + np.asarray([1e-4, 0, 0, 0, 0, 0, 0]))
    results[group] = {"valid": path is not None, "obstacles": backend.obstacles}
output = project / ".runtime/right_home_group_diagnosis.json"
output.write_text(json.dumps(results, indent=2))
CONNECTOR_RESULT = {"accepted": True, "results": results, "output": str(output)}
