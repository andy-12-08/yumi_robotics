"""Write the live placement-marker geometry and transform for host inspection."""

import json
from pathlib import Path

import omni.usd
from pxr import Usd, UsdGeom


root = Path(__file__).resolve().parents[1]
stage = omni.usd.get_context().get_stage()
prim = stage.GetPrimAtPath("/World/Final_Place_Target")
payload = {"exists": bool(prim)}
if prim:
    mesh = UsdGeom.Mesh(prim)
    points = mesh.GetPointsAttr().Get() or []
    matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    world = [matrix.Transform(point) for point in points]
    payload.update(
        local_points=[[float(v) for v in point] for point in points],
        world_points=[[float(v) for v in point] for point in world],
        local_to_world=[[float(matrix[row][column]) for column in range(4)] for row in range(4)],
        x_extent_m=(max(float(p[0]) for p in world) - min(float(p[0]) for p in world)) if world else None,
        y_extent_m=(max(float(p[1]) for p in world) - min(float(p[1]) for p in world)) if world else None,
    )
green_meshes = []
for candidate in stage.Traverse():
    if not candidate.IsA(UsdGeom.Mesh):
        continue
    candidate_mesh = UsdGeom.Mesh(candidate)
    colors = candidate_mesh.GetDisplayColorAttr().Get() or []
    if not colors or not (float(colors[0][1]) > 0.5 and float(colors[0][1]) > float(colors[0][0]) * 1.5):
        continue
    candidate_points = candidate_mesh.GetPointsAttr().Get() or []
    candidate_matrix = UsdGeom.Xformable(candidate).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    candidate_world = [candidate_matrix.Transform(point) for point in candidate_points]
    green_meshes.append({
        "path": str(candidate.GetPath()),
        "color": [float(v) for v in colors[0]],
        "point_count": len(candidate_points),
        "world_points": [[float(v) for v in point] for point in candidate_world],
    })
payload["green_meshes"] = green_meshes
(root / "place_marker_audit.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
