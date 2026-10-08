"""Identify the housing proxy piece and margin that reject right home-clear."""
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
settings0 = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
task = load_config(PROJECT / "config/bimanual_pick_place.json")
assets = RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", settings0).build("empty")
q = np.radians(settings0["fixed_poses_deg"]["home_clear"])
# Move joint 2 farther inside its limit for the endpoint-validity probe.
dq = np.asarray((0.0, 1.0e-4, 0.0, 0.0, 0.0, 0.0, 0.0))


class OneHousingBox(PlanningWorldFactory):
    def __init__(self, *args, selected=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.selected = selected

    def obstacle_boxes(self):
        rows = self._housing_boxes()
        return rows if self.selected is None else [rows[self.selected]]


results = {}
for margin in (0.0, 0.001, 0.002, 0.003, 0.005):
    margin_results = {}
    for selected in (0, 1, 2, 3, 4, 5, None):
        settings = dict(settings0)
        settings["obstacle_safety_margin_m"] = margin
        factory = OneHousingBox(active_stage(), task, settings, selected=selected)
        backend = CumotionBackend(assets, factory, settings)
        key = "all" if selected is None else str(selected)
        margin_results[key] = backend.graph.plan_to_cspace_target(q, q + dq) is not None
    results[str(margin)] = margin_results

output = PROJECT / ".runtime/right_housing_box_diagnosis.json"
output.write_text(json.dumps(results, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "output": str(output), "results": results}
