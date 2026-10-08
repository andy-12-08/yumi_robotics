import json
from pathlib import Path

import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics


stage = omni.usd.get_context().get_stage()
root = stage.GetPrimAtPath("/yumi")
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
rows = []
for prim in Usd.PrimRange(root):
    if not prim.HasAPI(UsdPhysics.CollisionAPI):
        continue
    enabled = prim.GetAttribute("physics:collisionEnabled").Get()
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    rows.append(
        {
            "path": str(prim.GetPath()),
            "enabled": True if enabled is None else bool(enabled),
            "minimum_m": list(box.GetMin()),
            "maximum_m": list(box.GetMax()),
        }
    )

body_terms = ("body", "base", "stand", "column", "pedestal", "foot", "leg")
body_rows = [row for row in rows if any(term in row["path"].lower() for term in body_terms)]
result = {
    "total_robot_colliders": len(rows),
    "enabled_robot_colliders": sum(row["enabled"] for row in rows),
    "body_like_colliders": body_rows,
    "all_colliders": rows,
    "body_named_prims": [],
}
static_body = UsdGeom.Mesh.Get(stage, "/World/YuMiBodyCollision")
if static_body:
    points = list(static_body.GetPointsAttr().Get())
    result["static_body_point_bounds_m"] = {
        "minimum": [min(float(p[i]) for p in points) for i in range(3)],
        "maximum": [max(float(p[i]) for p in points) for i in range(3)],
        "approximation": static_body.GetPrim().GetAttribute("physics:approximation").Get(),
    }
for prim in Usd.PrimRange(root):
    path = str(prim.GetPath())
    if not any(term in path.lower() for term in body_terms):
        continue
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    result["body_named_prims"].append({
        "path": path,
        "type": prim.GetTypeName(),
        "minimum_m": list(box.GetMin()),
        "maximum_m": list(box.GetMax()),
    })
project = Path(__file__).resolve().parents[1]
(project / ".runtime/yumi_body_collider_audit.json").write_text(
    json.dumps(result, indent=2), encoding="utf-8"
)
CONNECTOR_RESULT = result
