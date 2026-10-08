"""Report live status of the physical cuMotion execution."""
import builtins
import json
from pathlib import Path

run = getattr(builtins, "_real_reference_rim_lift", None)
BRIDGE_RESULT = {
    "ok": True,
    "exists": run is not None,
    "done": None if run is None else bool(run.done),
    "phase": None if run is None else run.phase,
    "frame": None if run is None else int(run.frame),
    "tick": None if run is None else int(run.tick),
    "maximum_tracking_error_deg": None if run is None else float(run.max_track),
}
(Path(__file__).resolve().parents[1] / ".runtime/real_reference_live_status.json").write_text(
    json.dumps(BRIDGE_RESULT, indent=2), encoding="utf-8"
)
