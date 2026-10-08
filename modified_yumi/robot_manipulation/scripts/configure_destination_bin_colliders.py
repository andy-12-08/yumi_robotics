"""Create static open-top box colliders for every destination bin."""
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics

stage = omni.usd.get_context().get_stage()
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])

bins = []
for prim in stage.Traverse():
    path = str(prim.GetPath())
    if "tn__Binv" not in path or prim.GetParent().GetPath().pathString.endswith("tn__Binv53_f6x5"):
        continue
    # Only use the bin assembly root, not its child mesh.
    if not prim.GetName().startswith("tn__Binv"):
        continue
    bins.append(prim)

root = stage.DefinePrim("/World/DestinationBinColliders", "Xform")
results = []
for index, bin_prim in enumerate(bins):
    aligned = cache.ComputeWorldBound(bin_prim).ComputeAlignedRange()
    lo, hi = aligned.GetMin(), aligned.GetMax()
    sx, sy, sz = float(hi[0]-lo[0]), float(hi[1]-lo[1]), float(hi[2]-lo[2])
    cx, cy = float((lo[0]+hi[0])*0.5), float((lo[1]+hi[1])*0.5)
    thickness = 0.008
    group = stage.DefinePrim(f"/World/DestinationBinColliders/bin_{index}", "Xform")
    specs = {
        "floor": ((cx, cy, float(lo[2] + thickness*0.5)), (sx, sy, thickness)),
        "wall_x_min": ((float(lo[0] + thickness*0.5), cy, float((lo[2]+hi[2])*0.5)), (thickness, sy, sz)),
        "wall_x_max": ((float(hi[0] - thickness*0.5), cy, float((lo[2]+hi[2])*0.5)), (thickness, sy, sz)),
        "wall_y_min": ((cx, float(lo[1] + thickness*0.5), float((lo[2]+hi[2])*0.5)), (sx, thickness, sz)),
        "wall_y_max": ((cx, float(hi[1] - thickness*0.5), float((lo[2]+hi[2])*0.5)), (sx, thickness, sz)),
    }
    collider_paths = []
    for name, (center, size) in specs.items():
        cube = UsdGeom.Cube.Define(stage, group.GetPath().AppendChild(name))
        cube.CreateSizeAttr(1.0)
        cube.CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        xf = UsdGeom.Xformable(cube)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*center))
        xf.AddScaleOp().Set(Gf.Vec3d(*size))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr().Set(True)
        collider_paths.append(str(cube.GetPath()))
    results.append({"bin": str(bin_prim.GetPath()), "bounds_m": [list(lo), list(hi)], "colliders": collider_paths})

CONNECTOR_RESULT = {"accepted": True, "bin_count": len(results), "colliders_per_bin": 5, "results": results}
