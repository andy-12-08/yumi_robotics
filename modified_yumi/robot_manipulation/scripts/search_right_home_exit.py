"""Find minimum-change collision-free seeds near the fixed right-arm home."""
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
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory

PROJECT = HERE.parent
REPOSITORY = PROJECT.parents[1]
settings = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
settings["max_graph_iterations"] = 1500
task = load_config(PROJECT / "config/bimanual_pick_place.json")
assets = RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", settings).build("empty")
backend = CumotionBackend(assets, PlanningWorldFactory(active_stage(), task, settings), settings)
home = np.radians(settings["fixed_poses_deg"]["home"])
rng = np.random.default_rng(240924)
tiny = np.asarray((0.0, 1.0e-4, 0.0, 0.0, 0.0, 0.0, 0.0))

# First enumerate structured minimal departures, then increasingly broad samples.
offsets_deg = []
for j2 in (0.5, 1, 2, 3, 5, 8, 12, 18, 25):
    for j1 in (0, -2, 2, -5, 5, -10, 10):
        for j3 in (0, -2, 2, -5, 5, -10, 10):
            offsets_deg.append((j1, j2, j3, 0, 0, 0, 0))
for scale in (3, 6, 10, 16, 24, 35):
    for _ in range(180):
        d = rng.normal(0.0, scale, 7)
        d[1] = abs(d[1]) + 0.5
        d[3:] *= 0.65
        offsets_deg.append(tuple(d))

candidates = []
seen = set()
for offset in sorted(offsets_deg, key=lambda d: float(np.linalg.norm(d))):
    q = home + np.radians(offset)
    key = tuple(np.round(q, 5))
    if key in seen:
        continue
    seen.add(key)
    if backend.graph.plan_to_cspace_target(q, q + tiny) is None:
        continue
    candidates.append({
        "pose_deg": np.degrees(q).tolist(),
        "offset_deg": list(map(float, offset)),
        "cost_rad": float(np.linalg.norm(np.radians(offset))),
    })
    if len(candidates) >= 40:
        break

output = PROJECT / ".runtime/right_home_exit_candidates.json"
result = {"tested": len(seen), "valid_count": len(candidates), "candidates": candidates}
output.write_text(json.dumps(result, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "output": str(output), **result}
