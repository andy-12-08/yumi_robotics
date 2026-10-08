"""Write candidate live scene paths for presentation semantic labeling."""

import json
from pathlib import Path

import omni.usd

from pick_place.configuration import PROJECT_ROOT


stage = omni.usd.get_context().get_stage()
candidates = []
for prim in stage.Traverse():
    path = str(prim.GetPath())
    lowered = path.lower()
    if any(word in lowered for word in ("target", "place", "marker", "cube", "ground")):
        candidates.append({"path": path, "type": prim.GetTypeName()})
output = PROJECT_ROOT / ".runtime" / "live_scene_candidate_paths.json"
output.write_text(json.dumps(candidates, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"submission": {"message": "Live scene paths written", "path": str(output)}}
