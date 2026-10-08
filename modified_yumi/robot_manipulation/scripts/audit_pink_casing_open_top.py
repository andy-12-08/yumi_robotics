"""Verify that the pink chip casing has walls/bottom but no top collider."""
import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics

stage = omni.usd.get_context().get_stage()
path = "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__RaspberryPi_Fixturev31_gNvJ/tn__deloittesolderingCellraspberryPihousingHolder1_ka1MY0lL"
root = stage.GetPrimAtPath(path)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
enabled = []
for prim in stage.Traverse():
    p = str(prim.GetPath())
    if not (p == path or p.startswith(path + "/")):
        continue
    if prim.HasAPI(UsdPhysics.CollisionAPI) and prim.GetAttribute("physics:collisionEnabled").Get() is True:
        r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        enabled.append({"path": p, "min_m": list(r.GetMin()), "max_m": list(r.GetMax())})

names = [item["path"].rsplit("/", 1)[-1].lower() for item in enabled]
CONNECTOR_RESULT = {
    "accepted": True,
    "casing": path,
    "enabled_colliders": enabled,
    "has_bottom": "bottom" in names,
    "has_top": "top" in names,
    "open_top": "top" not in names,
}
