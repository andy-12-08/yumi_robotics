"""Identify obstacle groups that invalidate the left-arm ingress endpoints."""
import importlib, json, sys
from pathlib import Path
import numpy as np

SCRIPTS = Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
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
base = json.loads((project / "config/left_cumotion_pipeline.json").read_text())
task = load_config(project / "config/bimanual_pick_place.json")
assets = RobotAssetFactory(repo, project / ".runtime", base).build("empty")
poses = base["fixed_poses_deg"]
groups = ("none", "fixture", "housing", "bin", "table", "robot_body", "right_arm", "all")
results = {}
for group in groups:
    settings = dict(base)
    settings["include_obstacle_groups"] = (
        [] if group == "none" else base["include_obstacle_groups"] if group == "all" else [group]
    )
    backend = CumotionBackend(assets, PlanningWorldFactory(active_stage(), task, settings), settings)
    endpoints = {}
    for name in ("home_clear", "approach_clear", "pregrasp"):
        q = np.radians(poses[name])
        path = backend.graph.plan_to_cspace_target(q, q + np.asarray([1e-4, 0, 0, 0, 0, 0, 0]))
        endpoints[name] = path is not None
    try:
        segment, _ = backend.plan("home_to_approach_clear", "empty", poses["home_clear"], poses["approach_clear"])
        plan = {"valid": True, "length_rad": segment.joint_length_rad}
    except Exception as error:
        plan = {"valid": False, "error": repr(error)}
    results[group] = {"endpoints": endpoints, "plan": plan, "obstacles": backend.obstacles}

output = project / ".runtime/left_planning_group_diagnosis.json"
output.write_text(json.dumps(results, indent=2))
CONNECTOR_RESULT = {"accepted": True, "results": results, "output": str(output)}
