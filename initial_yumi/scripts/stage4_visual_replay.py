"""Stage 4 visual replay for the Isaac UI Play button.

Run once in Isaac Script Editor or through the bridge, then press Play in the
Isaac UI. The sequence resets when playback stops so it can be replayed.
"""

import builtins
import json
from pathlib import Path

import carb
import omni.kit.app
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
OUT = PROJECT_ROOT / "stage4_visual_replay_result.json"
READY_OUT = PROJECT_ROOT / "stage4_visual_replay_ready.json"

CUBE_PATH = "/World/Hold_Test_Cube_35mm"
PLACE_MARKER_PATH = "/World/Stage4_Place_Target"
MAT_PATH = "/World/yumi_gripper_hold_physics_material"
GROUND_PATH = "/World/defaultGroundPlane"

CUBE_SIZE = 0.035
CUBE_MASS = 0.0005
CONTACT_OFFSET = 0.004
FINGER_COLLISION_APPROXIMATION = "convexHull"
GROUND_CUBE_Z = CUBE_SIZE * 0.5

START_XY = [0.340, -0.200]
PLACE_XY = [0.340, -0.100]
PICK = [-50.0, 43.5, -5.0, -10.0, -27.5, -6.5, 4.5]
LIFT = [-50.0, 20.0, 0.0, 20.0, -20.0, -20.0, 15.0]
PLACE_ABOVE = [-34.5, 20.0, -12.0, 20.0, -20.0, -20.0, 15.0]
LOWER_PLACE = [-34.5, 43.5, -12.0, -6.0, -27.5, -6.5, 4.5]
RETREAT = [-34.5, 20.0, -12.0, 20.0, -20.0, -20.0, 15.0]
LEFT_HOLD_AWAY = [45, -25, -25, 35, 20, 25, -15]

GRIPPER_OPEN = 0.035
GRIPPER_CLOSE = -0.008

SETTLE_OPEN_FRAMES = 45
CLOSE_FRAMES = 75
LIFT_FRAMES = 90
TRANSPORT_FRAMES = 90
LOWER_FRAMES = 90
RELEASE_FRAMES = 75
RETREAT_FRAMES = 90
FINAL_SETTLE_FRAMES = 60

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
FINGER_CONTACT_PROXY_PADS = [
    "/yumi/gripper_r_finger_l/stage4_contact_proxy_pad",
    "/yumi/gripper_r_finger_r/stage4_contact_proxy_pad",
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


def setup_physics(stage):
    if not stage.GetPrimAtPath("/physicsScene"):
        UsdPhysics.Scene.Define(stage, "/physicsScene")

    material = UsdShade.Material.Define(stage, MAT_PATH)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr().Set(100.0)
    api.CreateDynamicFrictionAttr().Set(100.0)
    api.CreateRestitutionAttr().Set(0.0)
    material.GetPrim().CreateAttribute("physxMaterial:frictionCombineMode", Sdf.ValueTypeNames.Token).Set("max")
    material.GetPrim().CreateAttribute("physxMaterial:restitutionCombineMode", Sdf.ValueTypeNames.Token).Set("min")

    ground = stage.GetPrimAtPath(GROUND_PATH)
    if ground:
        UsdPhysics.CollisionAPI.Apply(ground)

    for path in FINGER_COLLIDERS:
        prim = stage.GetPrimAtPath(path)
        if prim:
            set_attr(prim, "physics:collisionEnabled", True, Sdf.ValueTypeNames.Bool)
            set_attr(prim, "physics:approximation", FINGER_COLLISION_APPROXIMATION, Sdf.ValueTypeNames.Token)
            set_attr(prim, "physxCollision:contactOffset", CONTACT_OFFSET, Sdf.ValueTypeNames.Float)
            set_attr(prim, "physxCollision:restOffset", 0.0, Sdf.ValueTypeNames.Float)
            bind_material(prim, material)

    for path in FINGER_CONTACT_PROXY_PADS:
        if stage.GetPrimAtPath(path):
            stage.RemovePrim(path)
    return material


def set_arm_pose(stage, joint_paths, pose, update_state=False):
    for path, value in zip(joint_paths, pose):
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


def set_gripper(stage, target, update_state=False):
    for path in GRIPPER_JOINTS:
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        for name, value in [
            ("drive:linear:physics:stiffness", 18000.0),
            ("drive:linear:physics:damping", 1800.0),
            ("drive:linear:physics:maxForce", 9000.0),
            ("drive:linear:physics:targetPosition", target),
            ("drive:linear:physics:targetVelocity", 0.0),
        ]:
            set_attr(prim, name, value)
        if update_state:
            set_attr(prim, "state:linear:physics:position", target, Sdf.ValueTypeNames.Float)
            set_attr(prim, "state:linear:physics:velocity", 0.0, Sdf.ValueTypeNames.Float)


def create_cube(stage, material):
    if stage.GetPrimAtPath(CUBE_PATH):
        stage.RemovePrim(CUBE_PATH)
    cube = UsdGeom.Cube.Define(stage, CUBE_PATH)
    prim = cube.GetPrim()
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.0, 0.22, 1.0)])
    set_translate(prim, [START_XY[0], START_XY[1], GROUND_CUBE_Z])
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


def set_cube_kinematic(stage, enabled):
    prim = stage.GetPrimAtPath(CUBE_PATH)
    if not prim:
        return
    set_attr(prim, "physics:kinematicEnabled", bool(enabled), Sdf.ValueTypeNames.Bool)
    set_attr(prim, "physics:velocity", Gf.Vec3f(0.0, 0.0, 0.0), Sdf.ValueTypeNames.Vector3f)
    set_attr(prim, "physics:angularVelocity", Gf.Vec3f(0.0, 0.0, 0.0), Sdf.ValueTypeNames.Vector3f)


def create_place_marker(stage):
    if stage.GetPrimAtPath(PLACE_MARKER_PATH):
        stage.RemovePrim(PLACE_MARKER_PATH)
    marker = UsdGeom.Mesh.Define(stage, PLACE_MARKER_PATH)
    half = 0.025
    z = 0.0005
    marker.CreatePointsAttr(
        [
            Gf.Vec3f(PLACE_XY[0] - half, PLACE_XY[1] - half, z),
            Gf.Vec3f(PLACE_XY[0] + half, PLACE_XY[1] - half, z),
            Gf.Vec3f(PLACE_XY[0] + half, PLACE_XY[1] + half, z),
            Gf.Vec3f(PLACE_XY[0] - half, PLACE_XY[1] + half, z),
        ]
    )
    marker.CreateFaceVertexCountsAttr([4])
    marker.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    marker.CreateDisplayColorAttr([Gf.Vec3f(0.0, 0.8, 0.2)])


def smoothstep(t):
    return t * t * (3.0 - 2.0 * t)


def lerp_pose(a, b, alpha):
    return [x + (y - x) * alpha for x, y in zip(a, b)]


def world_translation(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return None
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()


def finger_reference(stage):
    local_x_mid = (-0.010890611447393894 + 0.024500317871570587) / 2.0
    local_y_mid = (-0.00485157361254096 + 0.016693616285920143) / 2.0
    local_z_tip = 0.052156250923871994
    local_z_body = 0.025078125414438546
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    tips = []
    bodies = []
    for path in FINGER_LINKS:
        prim = stage.GetPrimAtPath(path)
        if not prim:
            return None
        mat = cache.GetLocalToWorldTransform(prim)
        tips.append(mat.Transform(Gf.Vec3d(local_x_mid, local_y_mid, local_z_tip)))
        bodies.append(mat.Transform(Gf.Vec3d(local_x_mid, local_y_mid, local_z_body)))
    midpoint = (tips[0] + tips[1]) * 0.5
    body_midpoint = (bodies[0] + bodies[1]) * 0.5
    return midpoint, (midpoint - body_midpoint).GetNormalized()


def cube_to_pad(stage):
    cube = world_translation(stage, CUBE_PATH)
    ref = finger_reference(stage)
    if cube is None or ref is None:
        return None
    pad, _axis = ref
    return float((cube - pad).GetLength())


def xy_error(cube):
    if cube is None:
        return None
    dx = float(cube[0]) - PLACE_XY[0]
    dy = float(cube[1]) - PLACE_XY[1]
    return float((dx * dx + dy * dy) ** 0.5)


class Stage4VisualReplay:
    def __init__(self):
        self.stage = omni.usd.get_context().get_stage()
        self.timeline = omni.timeline.get_timeline_interface()
        self.frame = 0
        self.done = False
        self.started = False
        self.was_playing = False
        self.ready_for_play = False
        self.samples = []
        self.subscription = None
        self.total_frames = (
            SETTLE_OPEN_FRAMES
            + CLOSE_FRAMES
            + LIFT_FRAMES
            + TRANSPORT_FRAMES
            + LOWER_FRAMES
            + RELEASE_FRAMES
            + RETREAT_FRAMES
            + FINAL_SETTLE_FRAMES
        )

    def reset_scene_for_next_play(self, stop_timeline=False):
        if stop_timeline:
            self.timeline.stop()
        self.frame = 0
        self.done = False
        self.started = False
        self.samples = []
        material = setup_physics(self.stage)
        set_arm_pose(self.stage, LEFT_ARM_JOINTS, LEFT_HOLD_AWAY, update_state=True)
        set_arm_pose(self.stage, RIGHT_ARM_JOINTS, PICK, update_state=True)
        set_gripper(self.stage, GRIPPER_OPEN, update_state=True)
        create_cube(self.stage, material)
        create_place_marker(self.stage)
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/yumi", CUBE_PATH, PLACE_MARKER_PATH], True)
        self.ready_for_play = True

    def prepare(self):
        if not self.stage or not self.stage.GetPrimAtPath("/yumi"):
            raise RuntimeError("Missing /yumi. Open the YuMi stage first.")
        self.reset_scene_for_next_play(stop_timeline=True)
        stream = omni.kit.app.get_app().get_update_event_stream()
        self.subscription = stream.create_subscription_to_pop(self.on_update, name="yumi_stage4_visual_replay")
        payload = {
            "ready": True,
            "message": "Press Play in Isaac UI to run Stage 4 visual replay.",
            "start_xy": START_XY,
            "place_xy": PLACE_XY,
        }
        READY_OUT.write_text(json.dumps(payload, indent=2))
        carb.log_info(json.dumps(payload))

    def sample(self, phase):
        cube = world_translation(self.stage, CUBE_PATH)
        self.samples.append(
            {
                "frame": self.frame,
                "phase": phase,
                "cube_center": [float(cube[0]), float(cube[1]), float(cube[2])] if cube else None,
                "cube_to_pad_m": cube_to_pad(self.stage),
                "place_xy_error_m": xy_error(cube),
            }
        )

    def phase_pose(self):
        f = self.frame
        b0 = SETTLE_OPEN_FRAMES
        b1 = b0 + CLOSE_FRAMES
        b2 = b1 + LIFT_FRAMES
        b3 = b2 + TRANSPORT_FRAMES
        b4 = b3 + LOWER_FRAMES
        b5 = b4 + RELEASE_FRAMES
        b6 = b5 + RETREAT_FRAMES

        if f < b0:
            return "settle_open", PICK, GRIPPER_OPEN
        if f < b1:
            return "close_gripper", PICK, GRIPPER_CLOSE
        if f < b2:
            alpha = smoothstep((f - b1) / float(max(1, LIFT_FRAMES - 1)))
            return "lift", lerp_pose(PICK, LIFT, alpha), GRIPPER_CLOSE
        if f < b3:
            alpha = smoothstep((f - b2) / float(max(1, TRANSPORT_FRAMES - 1)))
            return "transport", lerp_pose(LIFT, PLACE_ABOVE, alpha), GRIPPER_CLOSE
        if f < b4:
            alpha = smoothstep((f - b3) / float(max(1, LOWER_FRAMES - 1)))
            return "lower_to_place", lerp_pose(PLACE_ABOVE, LOWER_PLACE, alpha), GRIPPER_CLOSE
        if f < b5:
            return "release_open", LOWER_PLACE, GRIPPER_OPEN
        if f < b6:
            alpha = smoothstep((f - b5) / float(max(1, RETREAT_FRAMES - 1)))
            return "retreat", lerp_pose(LOWER_PLACE, RETREAT, alpha), GRIPPER_OPEN
        return "final_settle", RETREAT, GRIPPER_OPEN

    def on_update(self, _event):
        if not self.timeline.is_playing():
            if self.was_playing:
                self.was_playing = False
                self.reset_scene_for_next_play(stop_timeline=False)
            return
        if self.done:
            return
        if not self.was_playing:
            self.was_playing = True
            if not self.ready_for_play:
                self.reset_scene_for_next_play(stop_timeline=False)
        if not self.started:
            self.started = True
            self.frame = 0
            self.ready_for_play = False
            self.sample("play_started")

        phase, pose, gripper = self.phase_pose()
        set_arm_pose(self.stage, RIGHT_ARM_JOINTS, pose)
        set_gripper(self.stage, gripper)

        boundaries = {
            0,
            SETTLE_OPEN_FRAMES - 1,
            SETTLE_OPEN_FRAMES + CLOSE_FRAMES - 1,
            SETTLE_OPEN_FRAMES + CLOSE_FRAMES + LIFT_FRAMES - 1,
            SETTLE_OPEN_FRAMES + CLOSE_FRAMES + LIFT_FRAMES + TRANSPORT_FRAMES - 1,
            SETTLE_OPEN_FRAMES + CLOSE_FRAMES + LIFT_FRAMES + TRANSPORT_FRAMES + LOWER_FRAMES - 1,
            SETTLE_OPEN_FRAMES + CLOSE_FRAMES + LIFT_FRAMES + TRANSPORT_FRAMES + LOWER_FRAMES + RELEASE_FRAMES - 1,
            self.total_frames - 1,
        }
        if self.frame in boundaries:
            self.sample(phase)

        self.frame += 1
        if self.frame >= self.total_frames:
            self.finish()

    def finish(self):
        self.done = True
        final_cube = world_translation(self.stage, CUBE_PATH)
        final_dist = cube_to_pad(self.stage)
        final_xy_error = xy_error(final_cube)
        passed = bool(
            final_cube
            and final_cube[2] < 0.055
            and final_dist is not None
            and final_dist > 0.060
            and final_xy_error is not None
            and final_xy_error < 0.080
        )
        result = {
            "stage": "Stage 4 visual replay",
            "passed": passed,
            "frames": self.frame,
            "start_xy": START_XY,
            "place_xy": PLACE_XY,
            "final_cube_center": [float(final_cube[0]), float(final_cube[1]), float(final_cube[2])] if final_cube else None,
            "final_cube_to_pad_m": final_dist,
            "final_place_xy_error_m": final_xy_error,
            "samples": self.samples,
        }
        OUT.write_text(json.dumps(result, indent=2))
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/yumi", CUBE_PATH, PLACE_MARKER_PATH], True)
        carb.log_info(f"Stage 4 visual replay finished: {json.dumps(result)}")


old = getattr(builtins, "_yumi_stage4_visual_replay", None)
if old is not None and getattr(old, "subscription", None) is not None:
    old.done = True
    try:
        old.subscription.unsubscribe()
    except Exception:
        pass
    old.subscription = None

builtins._yumi_stage4_visual_replay = Stage4VisualReplay()
builtins._yumi_stage4_visual_replay.prepare()
