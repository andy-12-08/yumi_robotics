from bimanual.configuration import load_config
from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage
from pathlib import Path

project = Path(__file__).resolve().parents[1]
config = load_config(project / "config/bimanual_pick_place.json")
prim = active_stage().GetPrimAtPath(config.destination_bin_path)
lo, hi = bounds_min_max(prim)
CONNECTOR_RESULT = {"accepted": True, "path": config.destination_bin_path, "min_m": list(lo), "max_m": list(hi)}
