"""List small visible geometry near the source carrier as pickable candidates."""

import json
import sys
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage


project = Path(__file__).resolve().parents[1]
stage = active_stage()
rows = []
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Gprim):
        continue
    imageable = UsdGeom.Imageable(prim)
    if imageable.ComputeVisibility() == "invisible":
        continue
    try:
        lo, hi = (np.asarray(v, dtype=float) for v in bounds_min_max(prim))
    except Exception:
        continue
    size = hi - lo
    center = (lo + hi) / 2.0
    if not (0.05 < center[0] < 0.30 and -0.15 < center[1] < 0.08 and 0.23 < center[2] < 0.36):
        continue
    if np.max(size) > 0.20 or np.min(size) <= 0.0002:
        continue
    rows.append({
        "path": str(prim.GetPath()),
        "type": prim.GetTypeName(),
        "center_m": center.tolist(),
        "size_m": size.tolist(),
        "collision": bool(prim.GetAttribute("physics:collisionEnabled").Get() or False),
        "has_collision_api": prim.HasAPI(UsdPhysics.CollisionAPI),
        "has_rigid_body_api": prim.HasAPI(UsdPhysics.RigidBodyAPI),
        "rigid_body_enabled": prim.GetAttribute("physics:rigidBodyEnabled").Get(),
        "kinematic_enabled": prim.GetAttribute("physics:kinematicEnabled").Get(),
        "mass_kg": prim.GetAttribute("physics:mass").Get(),
    })
rows.sort(key=lambda row: float(np.prod(row["size_m"])))
output = project / ".runtime" / "pickable_chip_candidates.json"
output.write_text(json.dumps(rows, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "count": len(rows), "output": str(output), "rows": rows}
