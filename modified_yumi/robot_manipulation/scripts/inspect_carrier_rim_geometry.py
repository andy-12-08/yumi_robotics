"""Report carrier CAD and left gripper geometry in world coordinates."""
import json, sys
from pathlib import Path
from pxr import Sdf, Usd, UsdGeom

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
from bimanual.configuration import load_config
from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage

project = HERE.parent
config = load_config(project / "config/bimanual_pick_place.json")
stage = active_stage()
root = stage.GetPrimAtPath(Sdf.Path(config.object_path))
rows = []
for prim in Usd.PrimRange(root):
    if prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Cube):
        try:
            lo, hi = bounds_min_max(prim)
            rows.append({
                "path": str(prim.GetPath()),
                "type": prim.GetTypeName(),
                "min_m": [float(v) for v in lo],
                "max_m": [float(v) for v in hi],
                "size_m": [float(hi[i] - lo[i]) for i in range(3)],
                "center_m": [float((hi[i] + lo[i]) / 2) for i in range(3)],
                "collision": prim.GetAttribute("physics:collisionEnabled").Get(),
            })
        except Exception as exc:
            rows.append({"path": str(prim.GetPath()), "error": repr(exc)})
for side in ("l", "r"):
    for suffix in ("", "/flat_grasp_pad", "/flat_grasp_pad/shape", "/grasp_shelf"):
        path = f"{config.robot_root_path}/gripper_l_finger_{side}{suffix}"
        prim = stage.GetPrimAtPath(Sdf.Path(path))
        if prim:
            lo, hi = bounds_min_max(prim)
            rows.append({"path": path, "type": prim.GetTypeName(),
                         "min_m": [float(v) for v in lo], "max_m": [float(v) for v in hi],
                         "size_m": [float(hi[i]-lo[i]) for i in range(3)],
                         "center_m": [float((hi[i]+lo[i])/2) for i in range(3)],
                         "local_to_world": [[float(v) for v in row] for row in UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())]})
out = project / ".runtime/carrier_rim_geometry.json"
out.write_text(json.dumps(rows, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "count": len(rows), "output": str(out), "rows": rows}
