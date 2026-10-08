"""Connect and rank valid near-home exits to the corrected front pregrasp."""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend, joint_length
from cumotion_pipeline.world import PlanningWorldFactory

PROJECT = HERE.parent
REPOSITORY = PROJECT.parents[1]
settings = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
settings["max_graph_iterations"] = 5000
task = load_config(PROJECT / "config/bimanual_pick_place.json")
assets = RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", settings).build("empty")
backend = CumotionBackend(assets, PlanningWorldFactory(active_stage(), task, settings), settings)
exits = json.loads((PROJECT / ".runtime/right_home_exit_candidates.json").read_text())["candidates"]
aligned = json.loads((PROJECT / ".runtime/right_grasp_alignment_candidates.json").read_text())
selected = next(row for row in aligned["candidates"] if abs(row["world_y_correction_deg"] + 11.2) < 1.0e-6)
pre_deg = selected["pregrasp_pose_deg"]
pre = np.radians(pre_deg)
home = np.radians(settings["fixed_poses_deg"]["home"])

solutions = []
for index, item in enumerate(exits[:20]):
    start = np.radians(item["pose_deg"])
    path = backend.graph.plan_to_cspace_target(start, pre)
    if path is None:
        continue
    waypoints = np.asarray(path.get_waypoints().numpy(), float)
    graph_cost = joint_length(waypoints)
    solutions.append({
        "exit_index": index,
        "exit_pose_deg": item["pose_deg"],
        "home_exit_cost_rad": float(np.linalg.norm(start - home)),
        "graph_cost_rad": graph_cost,
        "total_approach_cost_rad": float(np.linalg.norm(start - home) + graph_cost),
        "waypoints_deg": np.degrees(waypoints).tolist(),
        "pregrasp_deg": pre_deg,
    })

solutions.sort(key=lambda row: row["total_approach_cost_rad"])
output = PROJECT / ".runtime/right_aligned_approach_connections.json"
result = {"tested": min(20, len(exits)), "solution_count": len(solutions), "solutions": solutions}
output.write_text(json.dumps(result, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "output": str(output), "tested": result["tested"], "solution_count": len(solutions), "best": solutions[0] if solutions else None}
