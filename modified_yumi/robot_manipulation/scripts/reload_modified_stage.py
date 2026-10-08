"""Reload the clean modified-YuMi workcell before a manipulation run."""

import json
from pathlib import Path

import omni.timeline
import omni.usd


PROJECT = Path(__file__).resolve().parents[1]
REPOSITORY = PROJECT.parents[1]
config = json.loads(
    (PROJECT / "config/bimanual_pick_place.json").read_text(encoding="utf-8")
)
stage_path = (REPOSITORY / config["stage_path"]).resolve()
omni.timeline.get_timeline_interface().stop()
opened = omni.usd.get_context().open_stage(str(stage_path))
CONNECTOR_RESULT = {
    "accepted": bool(opened),
    "message": "Clean modified-YuMi stage reloaded",
    "stage": str(stage_path),
}
