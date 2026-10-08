"""Identify which obstacle group blocks home-exit to aligned approach corridors."""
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
base = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
base["max_graph_iterations"] = 8000
task = load_config(PROJECT / "config/bimanual_pick_place.json")
start = np.radians(json.loads((PROJECT / ".runtime/right_home_exit_candidates.json").read_text())["candidates"][0]["pose_deg"])
tested = json.loads((PROJECT / ".runtime/right_aligned_approach_search.json").read_text())["tested"]
usable = [row for row in tested if row.get("reason") == "no_home_side_bridge"]
# Diagnose representative shortest, middle, and longest Cartesian stand-offs.
representatives = [usable[0], usable[len(usable)//2], usable[-1]]
groups = ("fixture", "housing", "bin", "table", "robot_body", "left_arm")
cases = {"none": [], "all": list(groups)}
cases.update({group: [group] for group in groups})
cases.update({f"all_except_{group}": [g for g in groups if g != group] for group in groups})
output = PROJECT / ".runtime/right_bridge_group_diagnosis.json"
progress = json.loads(output.read_text()) if output.exists() else {"next_index": 0, "results": {}}
ordered = list(cases.items())
index = int(progress["next_index"])
if index < len(ordered):
    case, enabled = ordered[index]
    cfg = dict(base)
    cfg["include_obstacle_groups"] = enabled
    backend = CumotionBackend(RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", cfg).build("empty"), PlanningWorldFactory(active_stage(), task, cfg), cfg)
    rows = []
    for candidate in representatives:
        goal = np.radians(candidate["pose_deg"])
        path = backend.graph.plan_to_cspace_target(start, goal)
        rows.append(None if path is None else joint_length(np.asarray(path.get_waypoints().numpy(), float)))
    progress["results"][case] = rows
    progress["next_index"] = index + 1
progress["total"] = len(ordered)
output.write_text(json.dumps(progress, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "output": str(output), "complete": progress["next_index"] == len(ordered), **progress, "representative_offsets": [r["offset_m"] for r in representatives]}
