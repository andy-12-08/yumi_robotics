"""
Stage 2 YuMi hold setup.

Run through scripts/isaac_yumi_bridge.py.

This applies the validated stopped pre-Play grasp setup:
- fixed separated arm pose
- cube between the right gripper fingers
- high-friction cube/finger contact
- gripper start state 0.014 m and close target 0.006 m

It verifies the setup from a fresh Play start, then leaves Isaac stopped at the
pre-Play setup so the user can press Play manually.
"""

import json
from pathlib import Path

import omni.kit.app
import omni.physx
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


def resolve_project_root():
    candidates = []
    if "__file__" in globals():
        candidates.append(Path(__file__).resolve().parents[1])
    cwd = Path.cwd()
    candidates.extend([cwd, cwd.parent])
    for candidate in candidates:
        if (candidate / "yumi" / "yumi_description" / "urdf" / "yumi.urdf").exists():
            return candidate
    return candidates[0]


PROJECT_ROOT = resolve_project_root()
OUT = PROJECT_ROOT / "stage2_hold_setup_result.json"

CUBE_PATH = "/World/Hold_Test_Cube_35mm"
MAT_PATH = "/World/yumi_gripper_hold_physics_material"
GROUND_PATH = "/World/defaultGroundPlane"
OLD_EXTRA_MAT = "/World/yumi_best_hold_physics_material"

CUBE_SIZE = 0.035
CUBE_MASS = 0.0005
CONTACT_OFFSET = 0.004
GRIPPER_START = 0.014
GRIPPER_TARGET = 0.006

RIGHT_ARM_JOINTS = [
    "/yumi/joints/yumi_joint_1_r",
    "/yumi/joints/yumi_joint_2_r",
    "/yumi/joints/yumi_joint_7_r",
    "/yumi/joints/yumi_joint_3_r",
    "/yumi/joints/yumi_joint_4_r",
    "/yumi/joints/yumi_joint_5_r",
    "/yumi/joints/yumi_joint_6_r",
]
LEFT_ARM_JOINTS = [
    "/yumi/joints/yumi_joint_1_l",
    "/yumi/joints/yumi_joint_2_l",
    "/yumi/joints/yumi_joint_7_l",
    "/yumi/joints/yumi_joint_3_l",
    "/yumi/joints/yumi_joint_4_l",
    "/yumi/joints/yumi_joint_5_l",
    "/yumi/joints/yumi_joint_6_l",
]
GRIPPER_JOINTS = ["/yumi/joints/gripper_r_joint", "/yumi/joints/gripper_r_joint_m"]
FINGER_LINKS = ["/yumi/gripper_r_finger_l", "/yumi/gripper_r_finger_r"]
FINGER_COLLIDERS = [
    "/yumi/gripper_r_finger_l/collisions/finger/node_STL_BINARY_",
    "/yumi/gripper_r_finger_r/collisions/finger/node_STL_BINARY_",
]

RIGHT_START_DEG = [-45, -25, 25, 35, -20, 25, 15]
LEFT_HOLD_AWAY_DEG = [45, -25, -25, 35, 20, 25, -15]


def set_attr(prim, name, value, type_name=None):
    attr = prim.GetAttribute(name)
    if not attr and type_name is not None:
        attr = prim.CreateAttribute(name, type_name)
    if attr:
        attr.Set(value)


def set_translate(prim, value):
    xform = UsdGeom.Xformable(prim)
    for op in xform.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            op.Set(Gf.Vec3d(*value))
            return
    xform.AddTranslateOp().Set(Gf.Vec3d(*value))


def set_scale(prim, value):
    xform = UsdGeom.Xformable(prim)
    for op in xform.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeScale:
            op.Set(Gf.Vec3d(*value))
            return
    xform.AddScaleOp().Set(Gf.Vec3d(*value))


def bind_material(prim, material):
    binding = UsdShade.MaterialBindingAPI.Apply(prim)
    try:
        binding.Bind(material, materialPurpose="physics")
    except TypeError:
        binding.Bind(material)


def step_physx(iface, frames, dt=1.0 / 60.0):
    for frame in range(frames):
        iface.update_simulation(dt, frame * dt)
        iface.update_transformations(True, True)


def setup_physics(stage):
    if stage.GetPrimAtPath(OLD_EXTRA_MAT):
        stage.RemovePrim(OLD_EXTRA_MAT)

    if not stage.GetPrimAtPath("/physicsScene"):
        UsdPhysics.Scene.Define(stage, "/physicsScene")

    if not stage.GetPrimAtPath(GROUND_PATH):
        ground = UsdGeom.Cube.Define(stage, GROUND_PATH)
        ground_prim = ground.GetPrim()
        ground.CreateSizeAttr(1.0)
        ground.CreateDisplayColorAttr([Gf.Vec3f(0.45, 0.45, 0.45)])
        set_translate(ground_prim, [0.0, 0.0, -0.005])
        set_scale(ground_prim, [3.0, 3.0, 0.005])
        UsdPhysics.CollisionAPI.Apply(ground_prim)

    material = UsdShade.Material.Define(stage, MAT_PATH)
    material_api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    material_api.CreateStaticFrictionAttr().Set(100.0)
    material_api.CreateDynamicFrictionAttr().Set(100.0)
    material_api.CreateRestitutionAttr().Set(0.0)
    material.GetPrim().CreateAttribute("physxMaterial:frictionCombineMode", Sdf.ValueTypeNames.Token).Set("max")
    material.GetPrim().CreateAttribute("physxMaterial:restitutionCombineMode", Sdf.ValueTypeNames.Token).Set("min")

    for path in FINGER_COLLIDERS:
        prim = stage.GetPrimAtPath(path)
        if prim:
            set_attr(prim, "physics:collisionEnabled", True, Sdf.ValueTypeNames.Bool)
            set_attr(prim, "physics:approximation", "convexHull", Sdf.ValueTypeNames.Token)
            set_attr(prim, "physxCollision:contactOffset", CONTACT_OFFSET, Sdf.ValueTypeNames.Float)
            set_attr(prim, "physxCollision:restOffset", 0.0, Sdf.ValueTypeNames.Float)
            bind_material(prim, material)
    return material


def set_arm_pose(stage, joint_paths, pose_deg, update_state=False):
    for path, value in zip(joint_paths, pose_deg):
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        set_attr(prim, "drive:angular:physics:targetPosition", float(value), Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:angular:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
        if update_state:
            set_attr(prim, "state:angular:physics:position", float(value), Sdf.ValueTypeNames.Float)
            set_attr(prim, "state:angular:physics:velocity", 0.0, Sdf.ValueTypeNames.Float)


def set_gripper(stage, state, target):
    for path in GRIPPER_JOINTS:
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        for name, value in [
            ("drive:linear:physics:stiffness", 12000.0),
            ("drive:linear:physics:damping", 1200.0),
            ("drive:linear:physics:maxForce", 6000.0),
            ("drive:linear:physics:targetPosition", target),
            ("drive:linear:physics:targetVelocity", 0.0),
            ("state:linear:physics:position", state),
            ("state:linear:physics:velocity", 0.0),
        ]:
            set_attr(prim, name, value)


def finger_reference(stage):
    local_x_mid = (-0.010890611447393894 + 0.024500317871570587) / 2.0
    local_y_mid = (-0.00485157361254096 + 0.016693616285920143) / 2.0
    local_z_tip = 0.052156250923871994
    local_z_body = 0.025078125414438546
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    tips = []
    bodies = []
    for path in FINGER_LINKS:
        mat = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
        tips.append(mat.Transform(Gf.Vec3d(local_x_mid, local_y_mid, local_z_tip)))
        bodies.append(mat.Transform(Gf.Vec3d(local_x_mid, local_y_mid, local_z_body)))
    midpoint = (tips[0] + tips[1]) * 0.5
    body_midpoint = (bodies[0] + bodies[1]) * 0.5
    return midpoint, (midpoint - body_midpoint).GetNormalized()


def create_cube(stage, material, center):
    if stage.GetPrimAtPath(CUBE_PATH):
        stage.RemovePrim(CUBE_PATH)
    cube = UsdGeom.Cube.Define(stage, CUBE_PATH)
    prim = cube.GetPrim()
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.0, 0.22, 1.0)])
    set_translate(prim, center)
    set_scale(prim, [CUBE_SIZE, CUBE_SIZE, CUBE_SIZE])
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(CUBE_MASS)
    set_attr(prim, "physics:kinematicEnabled", False, Sdf.ValueTypeNames.Bool)
    set_attr(prim, "physics:velocity", Gf.Vec3f(0.0, 0.0, 0.0), Sdf.ValueTypeNames.Vector3f)
    set_attr(prim, "physics:angularVelocity", Gf.Vec3f(0.0, 0.0, 0.0), Sdf.ValueTypeNames.Vector3f)
    set_attr(prim, "physxCollision:contactOffset", CONTACT_OFFSET, Sdf.ValueTypeNames.Float)
    set_attr(prim, "physxCollision:restOffset", 0.0, Sdf.ValueTypeNames.Float)
    set_attr(prim, "physxRigidBody:enableCCD", True, Sdf.ValueTypeNames.Bool)
    set_attr(prim, "physxRigidBody:solverPositionIterationCount", 96, Sdf.ValueTypeNames.Int)
    set_attr(prim, "physxRigidBody:solverVelocityIterationCount", 24, Sdf.ValueTypeNames.Int)
    bind_material(prim, material)


def cube_center(stage):
    prim = stage.GetPrimAtPath(CUBE_PATH)
    if not prim:
        return None
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()


def cube_to_pad(stage):
    cube = cube_center(stage)
    pad, _axis = finger_reference(stage)
    return float((cube - pad).GetLength()) if cube else 999.0


def author_preplay(stage, timeline, iface, leave=False):
    timeline.stop()
    iface.reset_simulation()
    material = setup_physics(stage)
    set_arm_pose(stage, RIGHT_ARM_JOINTS, RIGHT_START_DEG, update_state=True)
    set_arm_pose(stage, LEFT_ARM_JOINTS, LEFT_HOLD_AWAY_DEG, update_state=True)
    set_gripper(stage, GRIPPER_START, GRIPPER_START)
    iface.start_simulation()
    step_physx(iface, 45)
    pad, axis = finger_reference(stage)
    cube_position = pad + axis * -0.016

    timeline.stop()
    iface.reset_simulation()
    material = setup_physics(stage)
    set_arm_pose(stage, RIGHT_ARM_JOINTS, RIGHT_START_DEG, update_state=True)
    set_arm_pose(stage, LEFT_ARM_JOINTS, LEFT_HOLD_AWAY_DEG, update_state=True)
    set_gripper(stage, GRIPPER_START, GRIPPER_TARGET)
    create_cube(stage, material, cube_position)

    if leave:
        timeline.stop()
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/yumi", CUBE_PATH], True)
        app = omni.kit.app.get_app()
        for _ in range(10):
            app.update()


stage = omni.usd.get_context().get_stage()
timeline = omni.timeline.get_timeline_interface()
iface = omni.physx.get_physx_interface()

author_preplay(stage, timeline, iface)
iface.start_simulation()
step_physx(iface, 900)
final_cube = cube_center(stage)
final_dist = cube_to_pad(stage)
passed = bool(final_cube and final_cube[2] > 0.10 and final_dist < 0.055)

author_preplay(stage, timeline, iface, leave=True)

result = {
    "passed": passed,
    "stage": "2",
    "left_stage": "stopped_preplay_setup_ready_for_user_play",
    "cube_center_after_900_frames": [float(final_cube[0]), float(final_cube[1]), float(final_cube[2])] if final_cube else None,
    "cube_to_pad_after_900_frames_m": final_dist,
}
OUT.write_text(json.dumps(result, indent=2))
print(json.dumps(result, indent=2))
