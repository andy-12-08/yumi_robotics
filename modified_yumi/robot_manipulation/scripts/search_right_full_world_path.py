"""Run one checkpointed full-world graph query per connector invocation."""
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
REPO = PROJECT.parents[1]
OUTPUT = PROJECT / ".runtime/right_full_world_path.json"
cfg = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
cfg["max_graph_iterations"] = 8000
task = load_config(PROJECT / "config/bimanual_pick_place.json")
solution = json.loads((PROJECT / ".runtime/right_pad_centered_grasp.json").read_text())
validation = json.loads((PROJECT / ".runtime/right_pad_centered_path_validation.json").read_text())
exits = json.loads((PROJECT / ".runtime/right_home_exit_candidates.json").read_text())["candidates"][:4]
goals = [r["candidate_index"] for r in validation["candidate_results"] if r.get("ingress_valid")]
jobs = [(ei, gi, seed) for ei in range(len(exits)) for gi in goals for seed in range(3)]
progress = json.loads(OUTPUT.read_text()) if OUTPUT.exists() else {"next_job": 0, "solutions": []}
job_index = int(progress.get("next_job", 0))

if job_index < len(jobs):
    exit_index, candidate_index, seed = jobs[job_index]
    # Reconstructing the backend changes the graph planner's stochastic state
    # between invocations while keeping the collision world identical.
    backend = CumotionBackend(
        RobotAssetFactory(REPO, PROJECT / ".runtime", cfg).build("empty"),
        PlanningWorldFactory(active_stage(), task, cfg), cfg,
    )
    exit_row = exits[exit_index]
    goal_deg = solution["branch_candidates"][candidate_index]["pose_deg"]
    path = backend.graph.plan_to_cspace_target(
        np.radians(exit_row["pose_deg"]), np.radians(goal_deg)
    )
    row = {"job": job_index, "exit_index": exit_index,
           "candidate_index": candidate_index, "seed": seed, "found": path is not None}
    if path is not None:
        points = np.asarray(path.get_waypoints().numpy(), float)
        row.update({
            "exit_pose_deg": exit_row["pose_deg"],
            "pregrasp_pose_deg": goal_deg,
            "cost_rad": float(exit_row["cost_rad"]) + joint_length(points),
            "samples_deg": np.degrees(points).tolist(),
        })
        progress["solutions"].append(row)
    progress.setdefault("attempts", []).append({k: v for k, v in row.items() if k != "samples_deg"})
    progress["next_job"] = job_index + 1

progress["job_count"] = len(jobs)
progress["complete"] = progress["next_job"] >= len(jobs)
progress["solutions"].sort(key=lambda r: r["cost_rad"])
progress["passed"] = bool(progress["solutions"])
progress["best"] = progress["solutions"][0] if progress["solutions"] else None
OUTPUT.write_text(json.dumps(progress, indent=2))
CONNECTOR_RESULT = {
    "accepted": True, "output": str(OUTPUT), "next_job": progress["next_job"],
    "job_count": len(jobs), "passed": progress["passed"],
    "latest": progress.get("attempts", [None])[-1],
}
