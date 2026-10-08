"""Create and verify the independent collidable chip in the loaded stage."""
from pxr import Gf, UsdGeom, UsdPhysics
import omni.usd

stage = omni.usd.get_context().get_stage()
cube = UsdGeom.Cube.Define(stage, "/World/PickableChip")
cube.CreateSizeAttr(1.0)
cube.CreateDisplayColorAttr([Gf.Vec3f(0.04, 0.04, 0.05)])
xf = UsdGeom.Xformable(cube)
xf.ClearXformOpOrder()
xf.AddTranslateOp().Set(Gf.Vec3d(0.1324877679, -0.0279729686, 0.2969966878))
xf.AddScaleOp().Set(Gf.Vec3d(0.025, 0.030, 0.015))
chip = cube.GetPrim()
collision = UsdPhysics.CollisionAPI.Apply(chip)
collision.CreateCollisionEnabledAttr().Set(True)
rigid = UsdPhysics.RigidBodyAPI.Apply(chip)
rigid.CreateRigidBodyEnabledAttr().Set(True)
rigid.CreateKinematicEnabledAttr().Set(False)
UsdPhysics.MassAPI.Apply(chip).CreateMassAttr().Set(0.020)

CONNECTOR_RESULT = {
    "accepted": True,
    "path": str(chip.GetPath()),
    "has_collision_api": chip.HasAPI(UsdPhysics.CollisionAPI),
    "collision_enabled": chip.GetAttribute("physics:collisionEnabled").Get(),
    "has_rigid_body_api": chip.HasAPI(UsdPhysics.RigidBodyAPI),
    "rigid_body_enabled": chip.GetAttribute("physics:rigidBodyEnabled").Get(),
    "kinematic_enabled": chip.GetAttribute("physics:kinematicEnabled").Get(),
    "mass_kg": chip.GetAttribute("physics:mass").Get(),
    "dimensions_m": [0.025, 0.030, 0.015],
    "center_m": [0.1324877679, -0.0279729686, 0.2969966878],
}
