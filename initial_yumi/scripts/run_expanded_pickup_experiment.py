"""Load the production controller with experiment-only widened pickup guards."""

import builtins
import importlib
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
sys.modules.pop("ideal_robotic_system.isaac_rgbd", None)
importlib.invalidate_caches()
source = controller_path.read_text(encoding="utf-8")
replacements = {
    "WORKSPACE_X = [0.275, 0.430]": "WORKSPACE_X = [0.250, 0.450]",
    "WORKSPACE_Y = [-0.285, -0.045]": "WORKSPACE_Y = [-0.300, -0.040]",
    "PICKUP_WORKSPACE_X = [0.285, 0.430]": "PICKUP_WORKSPACE_X = [0.250, 0.450]",
    "PICKUP_WORKSPACE_Y = [-0.280, -0.085]": "PICKUP_WORKSPACE_Y = [-0.300, -0.050]",
    "ADAPTIVE_PICK_TILT_ANGLES_DEG = (2.0, 4.0, 6.0)": "ADAPTIVE_PICK_TILT_ANGLES_DEG = (2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0)",
    "ADAPTIVE_PICK_TILT_AZIMUTHS_DEG = (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)": "ADAPTIVE_PICK_TILT_AZIMUTHS_DEG = (0.0, 22.5, 45.0, 67.5, 90.0, 112.5, 135.0, 157.5, 180.0, 202.5, 225.0, 247.5, 270.0, 292.5, 315.0, 337.5)",
    "    return all(value >= -eps for value in signs) or all(value <= eps for value in signs)": (
        "    # Experiment-only guard: explicit target-side candidates.\n    return True"
    ),
}
for old, new in replacements.items():
    if old not in source:
        raise RuntimeError(f"Expanded experiment patch no longer matches: {old}")
    source = source.replace(old, new, 1)
namespace = {"__file__": str(controller_path), "__name__": "__expanded_pickup_experiment__"}
exec(compile(source, str(controller_path), "exec"), namespace)
builtins._yumi_expanded_pickup_namespace = namespace
