"""Report each chip descendant's world transform and bounds."""

import json
from pathlib import Path

from pxr import Usd, UsdGeom

from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage


project = Path(__file__).resolve().parents[1]
stage = active_stage()
chip = stage.GetPrimAtPath(
    "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/"
    "tn__RaspberryPi_Fixturev31_gNvJ/tn__PI_HOUSING_05_26_211_xc0/Body1"
)
rows = []
for prim in Usd.PrimRange(chip):
    if prim == chip:
        continue
    if not prim.IsA(UsdGeom.Gprim):
        continue
    lo, hi = bounds_min_max(prim)
    matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
    rows.append(
        {
            "path": str(prim.GetPath()),
            "type": prim.GetTypeName(),
            "visible": UsdGeom.Imageable(prim).ComputeVisibility() != "invisible",
            "collision_enabled": bool(prim.GetAttribute("physics:collisionEnabled").Get() or False),
            "origin_m": [float(v) for v in matrix.ExtractTranslation()],
            "bounds_min_m": list(lo),
            "bounds_max_m": list(hi),
        }
    )
out = project / ".runtime/chip_geometry.json"
out.write_text(json.dumps(rows, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "output": str(out), "geometry": rows}
