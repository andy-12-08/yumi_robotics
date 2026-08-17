"""Build publication figures for the physically confirmed target-side expansion."""

import importlib.util
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "initial_yumi" / "scripts" / "build_publication_pickup_workspace_figure.py"
spec = importlib.util.spec_from_file_location("publication_builder", SOURCE)
builder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(builder)

old_polygon, old_successes, failures = builder.load_records()
report = json.loads(
    (ROOT / "initial_yumi" / "target_side_frontier_physical_validation.json").read_text(encoding="utf-8")
)
new_successes = []
for label in sorted(set(item["label"] for item in report["outcomes"])):
    rows = [item for item in report["outcomes"] if item["label"] == label]
    if len(rows) == 3 and all(item["passed"] for item in rows):
        new_successes.append(tuple(rows[0]["xy_m"]))

expanded_polygon = [
    (0.285, -0.200), (0.290, -0.250), (0.330, -0.280), (0.360, -0.280),
    (0.380, -0.265), (0.395, -0.250), (0.410, -0.230), (0.430, -0.185),
    (0.425, -0.160), (0.415, -0.130), (0.400, -0.110), (0.385, -0.090),
    (0.375, -0.085), (0.370, -0.085), (0.360, -0.085), (0.345, -0.090),
    (0.330, -0.110), (0.310, -0.130), (0.305, -0.140),
]

builder.load_records = lambda: (expanded_polygon, old_successes + new_successes, failures)
map_image = builder.make_map()
map_out = ROOT / "images" / "yumi_pickup_workspace_expanded_publication_map.png"
figure_out = ROOT / "images" / "yumi_pickup_workspace_expanded_publication_figure.png"
map_image.save(map_out, quality=96)
builder.make_figure(map_image).save(figure_out, quality=96)
print(map_out)
print(figure_out)
