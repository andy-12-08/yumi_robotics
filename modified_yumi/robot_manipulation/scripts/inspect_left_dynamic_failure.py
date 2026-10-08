"""Inspect jaw state and grasp-pad geometry after a failed dynamic hold."""
import json, sys
from pathlib import Path
from pxr import Sdf

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage

stage = active_stage(); rows = {}
for ending in ("joint", "joint_m"):
    prim = stage.GetPrimAtPath(Sdf.Path(f"/yumi/joints/gripper_l_{ending}"))
    rows[ending] = {
        "position": prim.GetAttribute("state:linear:physics:position").Get(),
        "target": prim.GetAttribute("drive:linear:physics:targetPosition").Get(),
        "max_force": prim.GetAttribute("drive:linear:physics:maxForce").Get(),
    }
for side in ("l", "r"):
    prim = stage.GetPrimAtPath(Sdf.Path(f"/yumi/gripper_l_finger_{side}/flat_grasp_pad"))
    rows[f"pad_{side}_bounds"] = [list(v) for v in bounds_min_max(prim)] if prim else None
path = HERE.parent / ".runtime/left_dynamic_failure_inspection.json"
path.write_text(json.dumps(rows, indent=2))
CONNECTOR_RESULT = {"accepted": True, "rows": rows, "output": str(path)}
