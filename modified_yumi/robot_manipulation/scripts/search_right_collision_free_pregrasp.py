"""Find a right pregrasp IK branch valid in the complete collision world."""

import json
from pathlib import Path
import numpy as np
import importlib
import sys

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


PROJECT = Path(__file__).resolve().parents[1]
REPOSITORY = PROJECT.parents[1]
settings = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
task = load_config(PROJECT / "config/bimanual_pick_place.json")
ik = json.loads((PROJECT / ".runtime/right_task_endpoints.json").read_text())
assets = RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", settings).build("empty")
world_factory = PlanningWorldFactory(active_stage(), task, settings)
geometry = [{"path": p, "center": c.tolist(), "size": s.tolist()} for p, c, s in world_factory.obstacle_boxes()]
backend = CumotionBackend(assets, world_factory, settings)
home = np.radians(settings["fixed_poses_deg"]["home_clear"])
grasp = np.radians(settings["fixed_poses_deg"]["grasp"])

candidates = ik["candidate_summaries"]["pregrasp"]
rows = []
home_valid = backend.graph.plan_to_cspace_target(home, home + np.asarray([1e-4, 0, 0, 0, 0, 0, 0])) is not None
for index, candidate in enumerate(candidates):
    q = np.radians(candidate["pose_deg"])
    inbound = backend.graph.plan_to_cspace_target(home, q)
    # A tiny outgoing query distinguishes an invalid endpoint from a graph
    # search miss without requiring the contact motion itself to be planned.
    endpoint_valid = backend.graph.plan_to_cspace_target(q, q + np.asarray([1e-4, 0, 0, 0, 0, 0, 0]))
    to_grasp = backend.graph.plan_to_cspace_target(q, grasp)
    rows.append({
        "index": index,
        "pose_deg": candidate["pose_deg"],
        "home_path": inbound is not None,
        "endpoint_valid": endpoint_valid is not None,
        "grasp_path": to_grasp is not None,
        "home_waypoints": None if inbound is None else int(inbound.get_waypoints_count()),
        "cost_rad": None if inbound is None else float(np.linalg.norm(np.diff(np.asarray(inbound.get_waypoints().numpy()), axis=0), axis=1).sum()),
    })

viable = [row for row in rows if row["home_path"] and row["endpoint_valid"]]
viable.sort(key=lambda row: row["cost_rad"])
result = {"passed": bool(viable), "home_valid": home_valid, "candidates": rows, "best": viable[0] if viable else None, "obstacles": backend.obstacles, "geometry": geometry}
output = PROJECT / ".runtime/right_pregrasp_collision_search.json"
output.write_text(json.dumps(result, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "output": str(output), "passed": result["passed"], "viable": len(viable)}
