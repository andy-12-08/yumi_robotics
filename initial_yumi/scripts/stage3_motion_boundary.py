"""
Stage 3C YuMi motion boundary experiment.

Run through isaac_yumi_bridge.py, not directly in Script Editor.

This pushes beyond the conservative Stage 3B envelope:
- faster motions
- larger motions
- out-and-back motions

The goal is to find a practical boundary where the physical gripper hold starts
to fail, or to confirm a larger safe envelope.
"""

import json
from pathlib import Path

import omni.kit.app
import omni.physx
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


PROJECT_ROOT = Path(__file__).resolve().parents[1]
OUT = PROJECT_ROOT / "stage3_motion_boundary_result.json"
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

POSES = {
    "small_lift": [-45, -31, 31, 42, -20, 30, 15],
    "larger_lift": [-45, -36, 36, 48, -20, 35, 15],
    "large_lift": [-45, -42, 42, 55, -20, 41, 15],
    "sweep_right": [-35, -29, 31, 43, -13, 31, 24],
    "sweep_left": [-55, -29, 31, 43, -27, 31, 6],
    "combined_large": [-34, -40, 42, 54, -12, 40, 24],
}

TESTS = [
    {"name": "small_lift_fast_180", "segments": [(POSES["small_lift"], 180)]},
    {"name": "small_lift_fast_120", "segments": [(POSES["small_lift"], 120)]},
    {"name": "small_lift_fast_90", "segments": [(POSES["small_lift"], 90)]},
    {"name": "larger_lift_medium_240", "segments": [(POSES["larger_lift"], 240)]},
    {"name": "large_lift_slow_480", "segments": [(POSES["large_lift"], 480)]},
    {"name": "large_lift_medium_240", "segments": [(POSES["large_lift"], 240)]},
    {"name": "sweep_right_medium_240", "segments": [(POSES["sweep_right"], 240)]},
    {"name": "sweep_left_medium_240", "segments": [(POSES["sweep_left"], 240)]},
    {"name": "combined_large_slow_540", "segments": [(POSES["combined_large"], 540)]},
    {"name": "combined_large_medium_300", "segments": [(POSES["combined_large"], 300)]},
    {"name": "out_and_back_small_lift_180_each", "segments": [(POSES["small_lift"], 180), (RIGHT_START_DEG, 180)]},
    {"name": "out_and_back_combined_300_each", "segments": [(POSES["combined_large"], 300), (RIGHT_START_DEG, 300)]},
]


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


def smoothstep(t):
    return t * t * (3.0 - 2.0 * t)


def setup_physics(stage):
    if stage.GetPrimAtPath(OLD_EXTRA_MAT):
        stage.RemovePrim(OLD_EXTRA_MAT)
    if not stage.GetPrimAtPath("/physicsScene"):
        UsdPhysics.Scene.Define(stage, "/physicsScene")
    if not stage.GetPrimAtPath(GROUND_PATH):
        ground = UsdGeom.Cube.Define(stage, GROUND_PATH)
        gp = ground.GetPrim()
        ground.CreateSizeAttr(1.0)
        ground.CreateDisplayColorAttr([Gf.Vec3f(0.45, 0.45, 0.45)])
        set_translate(gp, [0, 0, -0.005])
        set_scale(gp, [3, 3, 0.005])
        UsdPhysics.CollisionAPI.Apply(gp)

    material = UsdShade.Material.Define(stage, MAT_PATH)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr().Set(100.0)
    api.CreateDynamicFrictionAttr().Set(100.0)
    api.CreateRestitutionAttr().Set(0.0)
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
        set_attr(prim, "drive:angular:physics:stiffness", 9000.0, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:angular:physics:damping", 900.0, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:angular:physics:maxForce", 10000.0, Sdf.ValueTypeNames.Float)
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
    set_attr(prim, "physics:velocity", Gf.Vec3f(0, 0, 0), Sdf.ValueTypeNames.Vector3f)
    set_attr(prim, "physics:angularVelocity", Gf.Vec3f(0, 0, 0), Sdf.ValueTypeNames.Vector3f)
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


def author_stage2_preplay(stage, timeline, iface, leave=False):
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


def run_segment(stage, iface, from_pose, to_pose, frames, tracker):
    for frame in range(frames):
        alpha = smoothstep(frame / float(max(1, frames - 1)))
        pose = [a + (b - a) * alpha for a, b in zip(from_pose, to_pose)]
        set_arm_pose(stage, RIGHT_ARM_JOINTS, pose, update_state=False)
        step_physx(iface, 1)
        cube = cube_center(stage)
        dist = cube_to_pad(stage)
        if cube:
            tracker["min_cube_z_m"] = min(tracker["min_cube_z_m"], float(cube[2]))
            tracker["max_cube_z_m"] = max(tracker["max_cube_z_m"], float(cube[2]))
        tracker["max_cube_to_pad_m"] = max(tracker["max_cube_to_pad_m"], dist)


def run_test(stage, timeline, iface, test):
    author_stage2_preplay(stage, timeline, iface)
    iface.start_simulation()
    step_physx(iface, 150)
    start_cube = cube_center(stage)
    start_dist = cube_to_pad(stage)
    tracker = {
        "min_cube_z_m": float(start_cube[2]) if start_cube else 999.0,
        "max_cube_z_m": float(start_cube[2]) if start_cube else -999.0,
        "max_cube_to_pad_m": start_dist,
    }
    current_pose = RIGHT_START_DEG
    for target, frames in test["segments"]:
        run_segment(stage, iface, current_pose, target, frames, tracker)
        current_pose = target
    step_physx(iface, 90)
    final_cube = cube_center(stage)
    final_dist = cube_to_pad(stage)
    passed = bool(
        final_cube
        and final_cube[2] > 0.10
        and final_dist < 0.065
        and tracker["max_cube_to_pad_m"] < 0.075
    )
    return {
        "name": test["name"],
        "segments": [{"target_deg": target, "frames": frames} for target, frames in test["segments"]],
        "passed": passed,
        "start_cube_center": [float(start_cube[0]), float(start_cube[1]), float(start_cube[2])] if start_cube else None,
        "start_cube_to_pad_m": start_dist,
        "final_cube_center": [float(final_cube[0]), float(final_cube[1]), float(final_cube[2])] if final_cube else None,
        "final_cube_to_pad_m": final_dist,
        "min_cube_z_m": tracker["min_cube_z_m"],
        "max_cube_z_m": tracker["max_cube_z_m"],
        "max_cube_to_pad_m": tracker["max_cube_to_pad_m"],
    }


stage = omni.usd.get_context().get_stage()
timeline = omni.timeline.get_timeline_interface()
iface = omni.physx.get_physx_interface()

results = [run_test(stage, timeline, iface, test) for test in TESTS]
passed = [r for r in results if r["passed"]]
failed = [r for r in results if not r["passed"]]

summary = {
    "total": len(results),
    "passed_count": len(passed),
    "failed_count": len(failed),
    "first_failure": failed[0]["name"] if failed else None,
    "largest_final_z_pass": max((r["final_cube_center"][2] for r in passed if r["final_cube_center"]), default=None),
    "fastest_pass_frames": min((sum(seg["frames"] for seg in r["segments"]) for r in passed), default=None),
}
summary["recommendation"] = (
    "A boundary was found; use the passed tests before first_failure as the current safe operating envelope."
    if failed
    else "No failure found. The current physical grasp tolerates all tested faster/larger motions; next test true pick-place path planning."
)

author_stage2_preplay(stage, timeline, iface, leave=True)

payload = {
    "method": "smooth joint-space boundary trajectories",
    "stage": "3C motion boundary",
    "start_pose_deg": RIGHT_START_DEG,
    "results": results,
    "summary": summary,
    "stage_left": "stopped_stage2_preplay_setup",
}
OUT.write_text(json.dumps(payload, indent=2))
print(OUT.read_text())
