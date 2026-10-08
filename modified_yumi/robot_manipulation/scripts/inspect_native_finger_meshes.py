"""List authored meshes under the left fingers and their collision state."""
import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics

stage=omni.usd.get_context().get_stage();rows=[]
cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy])
for side in ("l","r"):
 root=stage.GetPrimAtPath(f"/yumi/gripper_l_finger_{side}")
 for prim in Usd.PrimRange(root):
  if not prim.IsA(UsdGeom.Mesh):continue
  r=cache.ComputeWorldBound(prim).ComputeAlignedRange()
  mesh=UsdGeom.Mesh(prim);points=mesh.GetPointsAttr().Get()
  rows.append({"path":str(prim.GetPath()),"purpose":str(UsdGeom.Imageable(prim).ComputePurpose()),"point_count":0 if points is None else len(points),"extent":mesh.GetExtentAttr().Get(),"min":list(r.GetMin()),"max":list(r.GetMax()),"collision":prim.HasAPI(UsdPhysics.CollisionAPI),"enabled":prim.GetAttribute("physics:collisionEnabled").Get()})
CONNECTOR_RESULT={"accepted":True,"rows":rows}
