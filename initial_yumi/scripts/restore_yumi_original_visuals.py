"""Restore YuMi render visibility without disabling collision physics."""

import omni.usd
from pxr import UsdGeom

stage = omni.usd.get_context().get_stage()
if stage is None or not stage.GetPrimAtPath("/yumi"):
    raise RuntimeError("The loaded stage does not contain /yumi")

for prim in stage.Traverse():
    path = str(prim.GetPath())
    if not path.startswith("/yumi") or not prim.IsA(UsdGeom.Imageable):
        continue
    imageable = UsdGeom.Imageable(prim)
    segments = path.split("/")
    if "collisions" in segments:
        imageable.MakeInvisible()
    elif "visuals" in segments:
        imageable.MakeVisible()

# The link/finger containers themselves must remain inherited-visible.
for prim in stage.Traverse():
    path = str(prim.GetPath())
    if path.startswith("/yumi") and prim.IsA(UsdGeom.Imageable) and "/collisions" not in path:
        if path.endswith(("_l", "_r")) or path in ("/yumi", "/yumi/yumi_body", "/yumi/world"):
            UsdGeom.Imageable(prim).MakeVisible()
