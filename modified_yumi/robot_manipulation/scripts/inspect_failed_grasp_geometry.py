"""Measure chip and left-gripper visible/collision geometry at the paused grasp."""
import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics

stage = omni.usd.get_context().get_stage()
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])

def bounds(prim):
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return [list(r.GetMin()), list(r.GetMax())]

rows = []
paths = [
    "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__RaspberryPi_Fixturev31_gNvJ/tn__PI_HOUSING_05_26_211_xc0/Body1",
    "/yumi/gripper_l_finger_l",
    "/yumi/gripper_l_finger_r",
    "/yumi/gripper_l_base",
    "/yumi/yumi_link_7_l",
]
for path in paths:
    root = stage.GetPrimAtPath(path)
    if not root:
        continue
    rows.append({"path": path, "type": root.GetTypeName(), "bounds_m": bounds(root),
                 "collision": root.GetAttribute("physics:collisionEnabled").Get(),
                 "rigid": root.GetAttribute("physics:rigidBodyEnabled").Get()})
    for prim in stage.Traverse():
        p = str(prim.GetPath())
        if not p.startswith(path + "/"):
            continue
        if prim.IsA(UsdGeom.Gprim) or prim.HasAPI(UsdPhysics.CollisionAPI):
            rows.append({"path": p, "type": prim.GetTypeName(), "bounds_m": bounds(prim),
                         "collision": prim.GetAttribute("physics:collisionEnabled").Get(),
                         "has_collision_api": prim.HasAPI(UsdPhysics.CollisionAPI)})

CONNECTOR_RESULT = {"accepted": True, "rows": rows}
