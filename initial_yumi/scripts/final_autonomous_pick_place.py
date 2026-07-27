"""Final stage: autonomous pick-place with perception, planning, and recovery.

Run once in Isaac Script Editor or through the bridge, then press Play. This
script is intentionally a single visual/autonomy script, like Stage 4.

Capabilities:
- scene-based cube perception from the live USD transform
- bounded workspace planning from the perceived cube XY position
- physical gripper/contact grasping, no kinematic carry assist
- closed-loop retry if lift/transport/place verification fails
"""

import builtins
import json
import math
import os
import random
import time
from pathlib import Path

import carb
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
        urdf = candidate / "yumi" / "yumi_description" / "urdf" / "yumi.urdf"
        if urdf.exists():
            return candidate
    raise FileNotFoundError(
        "Could not locate project root containing yumi/yumi_description/urdf/yumi.urdf. "
        "Run this script from the project root or from its scripts directory."
    )


PROJECT_ROOT = resolve_project_root()
OUT = PROJECT_ROOT / "final_autonomous_pick_place_result.json"
READY_OUT = PROJECT_ROOT / "final_autonomous_pick_place_ready.json"
YUMI_URDF_PATH = PROJECT_ROOT / "yumi" / "yumi_description" / "urdf" / "yumi.urdf"
RUNTIME_DIR = PROJECT_ROOT / ".runtime"
LULA_DESCRIPTOR_PATH = RUNTIME_DIR / "yumi_lula_right_arm_descriptor.yaml"
LULA_TCP_URDF_PATH = RUNTIME_DIR / "yumi_lula_right_arm_tcp.urdf"

CUBE_PATH = "/World/Hold_Test_Cube_35mm"
PLACE_MARKER_PATH = "/World/Final_Place_Target"
PERCEPTION_MARKER_PATH = "/World/Final_Perceived_Cube_Target"
MAT_PATH = "/World/yumi_gripper_hold_physics_material"
GROUND_PATH = "/World/defaultGroundPlane"

CUBE_SIZE = 0.035
CUBE_MASS = 0.0005
CONTACT_OFFSET = 0.004
GROUND_CUBE_Z = CUBE_SIZE * 0.5

BASE_START_XY = [0.340, -0.200]
DEFAULT_INITIAL_CUBE_XY = [0.335, -0.185]
RANDOMIZE_INITIAL_CUBE_XY = True
PLACE_XY = [0.340, -0.100]
WORKSPACE_X = [0.325, 0.380]
WORKSPACE_Y = [-0.210, -0.095]
PICKUP_WORKSPACE_X = [0.325, 0.350]
PICKUP_WORKSPACE_Y = [-0.205, -0.185]
RANDOM_PICKUP_X = [0.330, 0.334]
RANDOM_PICKUP_Y = [-0.190, -0.186]
VALIDATED_PICKUP_AREA = {
    "x_range_m": RANDOM_PICKUP_X,
    "y_range_m": RANDOM_PICKUP_Y,
    "larger_planner_guard_x_range_m": PICKUP_WORKSPACE_X,
    "larger_planner_guard_y_range_m": PICKUP_WORKSPACE_Y,
    "excluded_or_marginal_regions": [
        "x below about 0.330 can let the approach/descent path push the cube before grasp",
        "x above about 0.336 was not reliable in random testing",
        "y below about -0.190 can let the descend path sweep the cube before grasp",
        "y above about -0.186 was too close to placement tolerance in earlier testing",
        "x >= 0.345 and y <= -0.200 is not validated",
    ],
    "random_spawn_x_range_m": RANDOM_PICKUP_X,
    "random_spawn_y_range_m": RANDOM_PICKUP_Y,
    "random_validation_summary": "Final random bounds are intentionally narrow and avoid observed approach/descent collisions and placement margins.",
}

PLANNER_MODE = "lula_tcp_differential_ik"
LULA_DESCRIPTOR_VERSION = "yumi-right-arm-tcp-dls-v1"

PICK = [-50.0, 43.5, -5.0, -10.0, -27.5, -6.5, 4.5]
LIFT = [-50.0, 20.0, 0.0, 20.0, -20.0, -20.0, 15.0]
PLACE_ABOVE = [-34.5, 20.0, -12.0, 20.0, -20.0, -20.0, 15.0]
LOWER_PLACE = [-34.5, 43.5, -12.0, -6.0, -27.5, -6.5, 4.5]
RETREAT = [-34.5, 20.0, -12.0, 20.0, -20.0, -20.0, 15.0]
RIGHT_READY = [-34.5, 20.0, -12.0, 20.0, -20.0, -20.0, 15.0]
LEFT_HOLD_AWAY = [45, -25, -25, 35, 20, 25, -15]

GRIPPER_OPEN = 0.035
GRIPPER_PLACE_RELEASE = 0.018
GRIPPER_RELEASE = GRIPPER_OPEN
GRIPPER_CLOSE = -0.008
PLACE_XY_TOLERANCE = 0.015
BAD_GRIP_PAD_DISTANCE_M = 0.045
BAD_GRIP_FINGER_IMBALANCE_M = 0.038
MIN_LIFTED_CUBE_Z = 0.050
LIFT_GRIP_CHECK_FRAME = 370
NEAR_PLACE_NO_REGRASP_RADIUS_M = 0.055

MAX_ATTEMPTS = 100
APPROACH_FRAMES = 70
DESCEND_FRAMES = 65
SETTLE_OPEN_FRAMES = 25
CLOSE_FRAMES = 140
LIFT_FRAMES = 110
TRANSPORT_FRAMES = 130
LOWER_FRAMES = 95
PLACE_HOLD_FRAMES = 20
RELEASE_FRAMES = 100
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
RIGHT_ARM_URDF_JOINTS = [
    "yumi_joint_1_r",
    "yumi_joint_2_r",
    "yumi_joint_7_r",
    "yumi_joint_3_r",
    "yumi_joint_4_r",
    "yumi_joint_5_r",
    "yumi_joint_6_r",
]
LEFT_ARM_URDF_JOINTS = [
    "yumi_joint_1_l",
    "yumi_joint_2_l",
    "yumi_joint_7_l",
    "yumi_joint_3_l",
    "yumi_joint_4_l",
    "yumi_joint_5_l",
    "yumi_joint_6_l",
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

IK_FRAME = "gripper_r_tcp"
TCP_LOCAL_OFFSET = [0.0000774865, 0.0001450307, 0.0368610377]
TCP_PICK_Z = GROUND_CUBE_Z
TCP_LIFT_Z = 0.122
TCP_PLACE_ABOVE_Z = 0.127
TCP_PLACE_Z = 0.022
TCP_GRASP_XY_CORRECTION = [0.0, 0.0]
TCP_PLACE_XY_CORRECTION = [-0.004, -0.020]
IK_POSITION_TOLERANCE = 0.002
IK_ORIENTATION_TOLERANCE = 0.18
MAX_IK_DEVIATION_FROM_STABLE_DEG = 45.0
DLS_MAX_ITERATIONS = 80
DLS_STEP_LIMIT_RAD = 0.045
DLS_DAMPING = 0.035
JOINT_LIMITS_DEG = [
    [-168.5, 168.5],
    [-143.5, 43.5],
    [-168.5, 168.5],
    [-123.5, 80.0],
    [-290.0, 290.0],
    [-88.0, 138.0],
    [-229.0, 229.0],
]

PICK_GRIPPER_BASE_ROT = [
    [-0.9989916170757742, -0.04433440837686791, 0.007085848305170843],
    [-0.04431025093950915, 0.9990115793772711, 0.003530712648745478],
    [-0.0072353765630073395, 0.0032131766218787172, -0.9999686619199568],
]
LIFT_GRIPPER_BASE_ROT = [
    [-0.9426410052341241, 0.28836633829282926, 0.16814514620049725],
    [0.30718354543467735, 0.9465000568491518, 0.09887321072329895],
    [-0.13063768470614656, 0.14485336490443673, -0.980791159223247],
]
PLACE_GRIPPER_BASE_ROT = [
    [-0.979440357988919, -0.20148903436115392, -0.009937513509387187],
    [-0.20108017986295937, 0.9711183990099967, 0.12843603999867306],
    [-0.01622795146712687, 0.12779367799883753, -0.9916680036457319],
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


def clamp(value, lo, hi):
    return min(max(value, lo), hi)


def in_workspace(xy):
    return WORKSPACE_X[0] <= float(xy[0]) <= WORKSPACE_X[1] and WORKSPACE_Y[0] <= float(xy[1]) <= WORKSPACE_Y[1]


def in_pickup_workspace(xy):
    eps = 0.001
    x = float(xy[0])
    y = float(xy[1])
    if y <= -0.200 + eps and x >= 0.345 - eps:
        return False
    return (
        PICKUP_WORKSPACE_X[0] - eps <= float(xy[0]) <= PICKUP_WORKSPACE_X[1] + eps
        and PICKUP_WORKSPACE_Y[0] - eps <= float(xy[1]) <= PICKUP_WORKSPACE_Y[1] + eps
    )


def choose_initial_cube_xy():
    if not RANDOMIZE_INITIAL_CUBE_XY:
        return list(DEFAULT_INITIAL_CUBE_XY)
    for _ in range(200):
        xy = [
            random.uniform(float(RANDOM_PICKUP_X[0]), float(RANDOM_PICKUP_X[1])),
            random.uniform(float(RANDOM_PICKUP_Y[0]), float(RANDOM_PICKUP_Y[1])),
        ]
        if in_pickup_workspace(xy):
            return xy
    carb.log_warn("Random pickup sampling fell back to default validated cube position.")
    return list(DEFAULT_INITIAL_CUBE_XY)


def setup_physics(stage):
    if not stage.GetPrimAtPath("/physicsScene"):
        UsdPhysics.Scene.Define(stage, "/physicsScene")

    material = UsdShade.Material.Define(stage, MAT_PATH)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr().Set(80.0)
    api.CreateDynamicFrictionAttr().Set(60.0)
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
            set_attr(prim, "physics:approximation", "convexHull", Sdf.ValueTypeNames.Token)
            set_attr(prim, "physxCollision:contactOffset", CONTACT_OFFSET, Sdf.ValueTypeNames.Float)
            set_attr(prim, "physxCollision:restOffset", 0.0, Sdf.ValueTypeNames.Float)
            bind_material(prim, material)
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


def create_cube(stage, material, xy=None):
    if xy is None:
        xy = DEFAULT_INITIAL_CUBE_XY
    if stage.GetPrimAtPath(CUBE_PATH):
        stage.RemovePrim(CUBE_PATH)
    cube = UsdGeom.Cube.Define(stage, CUBE_PATH)
    prim = cube.GetPrim()
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.0, 0.22, 1.0)])
    set_translate(prim, [xy[0], xy[1], GROUND_CUBE_Z])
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


def create_square_marker(stage, path, xy, color, half=0.025, z=0.0005):
    prim = stage.GetPrimAtPath(path)
    marker = UsdGeom.Mesh(prim) if prim else UsdGeom.Mesh.Define(stage, path)
    marker.CreatePointsAttr(
        [
            Gf.Vec3f(xy[0] - half, xy[1] - half, z),
            Gf.Vec3f(xy[0] + half, xy[1] - half, z),
            Gf.Vec3f(xy[0] + half, xy[1] + half, z),
            Gf.Vec3f(xy[0] - half, xy[1] + half, z),
        ]
    )
    marker.CreateFaceVertexCountsAttr([4])
    marker.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    marker.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def smoothstep(t):
    return t * t * (3.0 - 2.0 * t)


def lerp_pose(a, b, alpha):
    return [x + (y - x) * alpha for x, y in zip(a, b)]


def phase_lengths():
    return [
        APPROACH_FRAMES,
        DESCEND_FRAMES,
        SETTLE_OPEN_FRAMES,
        CLOSE_FRAMES,
        LIFT_FRAMES,
        TRANSPORT_FRAMES,
        LOWER_FRAMES,
        PLACE_HOLD_FRAMES,
        RELEASE_FRAMES,
        RETREAT_FRAMES,
        FINAL_SETTLE_FRAMES,
    ]


def phase_boundary_frames():
    total = 0
    frames = {0}
    for length in phase_lengths()[:-1]:
        total += length
        frames.add(total - 1)
    return frames


def total_task_frames():
    return sum(phase_lengths())


def close_grip_check_frame():
    return APPROACH_FRAMES + DESCEND_FRAMES + SETTLE_OPEN_FRAMES + int(CLOSE_FRAMES * 0.85)


def deg_to_rad(pose):
    return [math.radians(float(value)) for value in pose]


def rad_to_deg(pose):
    return [math.degrees(float(value)) for value in pose]


def vector_distance(a, b):
    return float(sum((float(x) - float(y)) ** 2 for x, y in zip(a, b)) ** 0.5)


def corrected_tcp_xy(xy):
    return [float(xy[0]) + TCP_GRASP_XY_CORRECTION[0], float(xy[1]) + TCP_GRASP_XY_CORRECTION[1]]


def corrected_place_tcp_xy(xy):
    return [float(xy[0]) + TCP_PLACE_XY_CORRECTION[0], float(xy[1]) + TCP_PLACE_XY_CORRECTION[1]]


def max_abs_joint_delta(a, b):
    return max(abs(float(x) - float(y)) for x, y in zip(a, b))


def matrix_distance(a, b):
    return float(sum((float(x) - float(y)) ** 2 for row_a, row_b in zip(a, b) for x, y in zip(row_a, row_b)) ** 0.5)


def lula_descriptor_text():
    fixed_rules = []
    for joint in LEFT_ARM_URDF_JOINTS:
        fixed_rules.append((joint, 0.0))
    for joint in ["gripper_r_joint", "gripper_r_joint_m", "gripper_l_joint", "gripper_l_joint_m"]:
        fixed_rules.append((joint, 0.025))

    lines = [
        "api_version: 1.0",
        "cspace:",
    ]
    for joint in RIGHT_ARM_URDF_JOINTS:
        lines.append(f"  - {joint}")
    lines += [
        "root_link: yumi_base_link",
        "default_q: [" + ", ".join(f"{value:.8f}" for value in deg_to_rad(RIGHT_READY)) + "]",
        "acceleration_limits: [10, 10, 10, 10, 10, 10, 10]",
        "jerk_limits: [1000, 1000, 1000, 1000, 1000, 1000, 1000]",
        "cspace_to_urdf_rules:",
    ]
    for name, value in fixed_rules:
        lines.append(f"  - {{name: {name}, rule: fixed, value: {value}}}")
    lines += [
        "collision_spheres:",
        "  - yumi_body:",
        "    - {center: [0, 0, 0.2], radius: 0.05}",
    ]
    return "\n".join(lines) + "\n"


def yumi_tcp_urdf_text():
    text = YUMI_URDF_PATH.read_text(encoding="utf-8")
    tcp_block = f"""
  <link name="{IK_FRAME}"/>
  <joint name="{IK_FRAME}_joint" type="fixed">
    <parent link="gripper_r_base"/>
    <child link="{IK_FRAME}"/>
    <origin rpy="0 0 0" xyz="{TCP_LOCAL_OFFSET[0]:.10f} {TCP_LOCAL_OFFSET[1]:.10f} {TCP_LOCAL_OFFSET[2]:.10f}"/>
  </joint>
"""
    if f'name="{IK_FRAME}"' not in text:
        text = text.replace("</robot>", tcp_block + "</robot>")
    return text


def ensure_lula_descriptor():
    text = lula_descriptor_text()
    urdf_text = yumi_tcp_urdf_text()
    RUNTIME_DIR.mkdir(parents=True, exist_ok=True)
    if not LULA_DESCRIPTOR_PATH.exists() or LULA_DESCRIPTOR_PATH.read_text(encoding="utf-8") != text:
        LULA_DESCRIPTOR_PATH.write_text(text, encoding="utf-8")
    if not LULA_TCP_URDF_PATH.exists() or LULA_TCP_URDF_PATH.read_text(encoding="utf-8") != urdf_text:
        LULA_TCP_URDF_PATH.write_text(urdf_text, encoding="utf-8")
    return LULA_DESCRIPTOR_PATH, LULA_TCP_URDF_PATH


def get_lula_ik_solver():
    cached = getattr(builtins, "_yumi_lula_ik_solver", None)
    if isinstance(cached, dict) and cached.get("version") == LULA_DESCRIPTOR_VERSION:
        return cached["solver"]

    from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver

    descriptor, tcp_urdf = ensure_lula_descriptor()
    solver = LulaKinematicsSolver(str(descriptor), str(tcp_urdf))
    try:
        solver.bfgs_max_iterations = 150
        solver.ccd_max_iterations = 200
        solver.bfgs_position_weight = 1.0
    except Exception:
        pass
    builtins._yumi_lula_ik_solver = {"version": LULA_DESCRIPTOR_VERSION, "solver": solver}
    return solver


def sync_lula_base_pose(_stage):
    solver = get_lula_ik_solver()
    return solver


def clamp_pose_to_limits_rad(q):
    for index, (lo_deg, hi_deg) in enumerate(JOINT_LIMITS_DEG):
        q[index] = clamp(float(q[index]), math.radians(lo_deg), math.radians(hi_deg))
    return q


def solve_dls_tcp_pose(target_position, seed_pose, label):
    import numpy as np

    solver = get_lula_ik_solver()
    target = np.array([float(value) for value in target_position], dtype=float)
    q = np.array(deg_to_rad(seed_pose), dtype=float)
    q = clamp_pose_to_limits_rad(q)
    best_q = q.copy()
    best_err = float("inf")
    best_pos = None
    h = 1e-4

    for _iteration in range(DLS_MAX_ITERATIONS):
        pos, _rot = solver.compute_forward_kinematics(IK_FRAME, q)
        pos = np.array(pos, dtype=float)
        err = target - pos
        norm = float(np.linalg.norm(err))
        if norm < best_err:
            best_err = norm
            best_q = q.copy()
            best_pos = pos.copy()
        if norm <= IK_POSITION_TOLERANCE:
            break

        jacobian = np.zeros((3, len(q)), dtype=float)
        for joint_index in range(len(q)):
            q_hi = q.copy()
            q_lo = q.copy()
            q_hi[joint_index] += h
            q_lo[joint_index] -= h
            pos_hi, _ = solver.compute_forward_kinematics(IK_FRAME, q_hi)
            pos_lo, _ = solver.compute_forward_kinematics(IK_FRAME, q_lo)
            jacobian[:, joint_index] = (np.array(pos_hi, dtype=float) - np.array(pos_lo, dtype=float)) / (2.0 * h)

        lhs = jacobian @ jacobian.T + (DLS_DAMPING**2) * np.eye(3)
        try:
            dq = jacobian.T @ np.linalg.solve(lhs, err)
        except Exception:
            dq = jacobian.T @ np.linalg.pinv(lhs) @ err
        dq_norm = float(np.linalg.norm(dq))
        if dq_norm > DLS_STEP_LIMIT_RAD:
            dq *= DLS_STEP_LIMIT_RAD / dq_norm
        q = clamp_pose_to_limits_rad(q + dq)

    pose = rad_to_deg(best_q)
    deviation = max_abs_joint_delta(pose, seed_pose)
    ok = best_err <= 0.006 and deviation <= MAX_IK_DEVIATION_FROM_STABLE_DEG
    if not ok:
        raise RuntimeError(
            f"DLS TCP IK failed for {label}: position_error_m={best_err:.4f}, stable_deviation_deg={deviation:.1f}"
        )
    return {
        "ok": True,
        "pose": pose,
        "position_error_m": best_err,
        "target": [float(v) for v in target],
        "fk_position": [float(v) for v in best_pos] if best_pos is not None else None,
        "stable_deviation_deg": deviation,
    }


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


def finger_tip_positions(stage):
    local_x_mid = (-0.010890611447393894 + 0.024500317871570587) / 2.0
    local_y_mid = (-0.00485157361254096 + 0.016693616285920143) / 2.0
    local_z_tip = 0.052156250923871994
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    tips = []
    for path in FINGER_LINKS:
        prim = stage.GetPrimAtPath(path)
        if not prim:
            return None
        tips.append(cache.GetLocalToWorldTransform(prim).Transform(Gf.Vec3d(local_x_mid, local_y_mid, local_z_tip)))
    return tips


def cube_to_pad(stage):
    cube = world_translation(stage, CUBE_PATH)
    ref = finger_reference(stage)
    if cube is None or ref is None:
        return None
    pad, _axis = ref
    return float((cube - pad).GetLength())


def grip_metrics(stage):
    cube = world_translation(stage, CUBE_PATH)
    tips = finger_tip_positions(stage)
    pad_dist = cube_to_pad(stage)
    if cube is None or tips is None:
        return {"cube_to_pad_m": pad_dist, "finger_imbalance_m": None, "finger_distances_m": None}
    distances = [float((cube - tip).GetLength()) for tip in tips]
    return {
        "cube_to_pad_m": pad_dist,
        "finger_imbalance_m": abs(distances[0] - distances[1]),
        "finger_distances_m": distances,
    }


def xy_error(cube, target_xy=None):
    if target_xy is None:
        target_xy = PLACE_XY
    if cube is None:
        return None
    dx = float(cube[0]) - target_xy[0]
    dy = float(cube[1]) - target_xy[1]
    return float((dx * dx + dy * dy) ** 0.5)


def adaptive_pick_pose(cube_xy):
    # Bounded pose planner learned from validated pickup/place poses. It covers
    # the original pickup strip plus the table path where a dropped cube can land.
    x = clamp(float(cube_xy[0]), WORKSPACE_X[0], WORKSPACE_X[1])
    y = clamp(float(cube_xy[1]), WORKSPACE_Y[0], WORKSPACE_Y[1])

    pick_x = clamp(x, PICKUP_WORKSPACE_X[0], PICKUP_WORKSPACE_X[1])
    pick_y = clamp(y, PICKUP_WORKSPACE_Y[0], PICKUP_WORKSPACE_Y[1])
    dx = pick_x - BASE_START_XY[0]
    dy = pick_y - BASE_START_XY[1]
    pickup_pose = [
        PICK[0] + 60.0 * dx + 170.0 * dy,
        PICK[1] - 320.0 * dx + 70.0 * dy,
        PICK[2] - 90.0 * dx - 40.0 * dy,
        PICK[3] + 260.0 * dx + 35.0 * dy,
        PICK[4] + 40.0 * dx + 85.0 * dy,
        PICK[5] - 115.0 * dx + 20.0 * dy,
        PICK[6] + 55.0 * dx + 70.0 * dy,
    ]
    path_alpha = clamp((y - BASE_START_XY[1]) / (PLACE_XY[1] - BASE_START_XY[1]), 0.0, 1.0)
    pose = lerp_pose(pickup_pose, LOWER_PLACE, smoothstep(path_alpha))
    pose[0] += 35.0 * (x - PLACE_XY[0]) * path_alpha
    pose[2] += -60.0 * (x - PLACE_XY[0]) * path_alpha
    pose[6] += 25.0 * (x - PLACE_XY[0]) * path_alpha
    return pose


class FinalAutonomousPickPlace:
    def __init__(self):
        self.stage = omni.usd.get_context().get_stage()
        self.timeline = omni.timeline.get_timeline_interface()
        self.frame = 0
        self.attempt_frame = 0
        self.attempt = 0
        self.done = False
        self.started = False
        self.was_playing = False
        self.ready_for_play = False
        self.samples = []
        self.attempts = []
        self.subscription = None
        self.pick_pose = PICK
        self.lift_pose = LIFT
        self.approach_pose = LIFT
        self.place_above_pose = PLACE_ABOVE
        self.place_pose = LOWER_PLACE
        self.recovery_pose = RIGHT_READY
        self.planner_mode = PLANNER_MODE
        self.planner_details = {}
        self.phase = "prepare"
        self.lift_replanned_after_close = False
        self.initial_cube_xy = choose_initial_cube_xy()
        self.run_id = f"final-{int(time.time() * 1000)}"

    def reset_scene_for_next_play(self, stop_timeline=False):
        if stop_timeline:
            self.timeline.stop()
        try:
            omni.physx.get_physx_interface().reset_simulation()
        except Exception:
            pass
        self.frame = 0
        self.attempt_frame = 0
        self.attempt = 0
        self.done = False
        self.started = False
        self.samples = []
        self.attempts = []
        self.phase = "prepare"
        self.lift_replanned_after_close = False
        self.initial_cube_xy = choose_initial_cube_xy()
        self.run_id = f"final-{int(time.time() * 1000)}"
        material = setup_physics(self.stage)
        create_cube(self.stage, material, self.initial_cube_xy)
        create_square_marker(self.stage, PLACE_MARKER_PATH, PLACE_XY, [0.0, 0.8, 0.2])
        create_square_marker(self.stage, PERCEPTION_MARKER_PATH, self.initial_cube_xy, [1.0, 0.65, 0.0], half=0.018, z=0.0008)
        set_arm_pose(self.stage, LEFT_ARM_JOINTS, LEFT_HOLD_AWAY, update_state=True)
        set_arm_pose(self.stage, RIGHT_ARM_JOINTS, RIGHT_READY, update_state=True)
        set_gripper(self.stage, GRIPPER_OPEN, update_state=True)
        self.plan_from_perception(update_state=False)
        set_gripper(self.stage, GRIPPER_OPEN, update_state=True)
        self.ready_for_play = True

    def plan_from_perception(self, update_state=False):
        cube = world_translation(self.stage, CUBE_PATH)
        if cube is None:
            perceived_xy = list(self.initial_cube_xy)
        else:
            perceived_xy = [float(cube[0]), float(cube[1])]
        self.current_perceived_xy = perceived_xy
        create_square_marker(self.stage, PERCEPTION_MARKER_PATH, perceived_xy, [1.0, 0.65, 0.0], half=0.018, z=0.0008)
        sync_lula_base_pose(self.stage)
        pick_tcp_xy = corrected_tcp_xy(perceived_xy)
        place_tcp_xy = corrected_place_tcp_xy(PLACE_XY)
        pick_target = [pick_tcp_xy[0], pick_tcp_xy[1], TCP_PICK_Z]
        approach_target = [pick_tcp_xy[0], pick_tcp_xy[1], TCP_LIFT_Z]
        lift_target = list(approach_target)
        place_above_target = [place_tcp_xy[0], place_tcp_xy[1], TCP_PLACE_ABOVE_Z]
        place_target = [place_tcp_xy[0], place_tcp_xy[1], TCP_PLACE_Z]
        try:
            approach = solve_dls_tcp_pose(approach_target, LIFT, "approach")
            pick = solve_dls_tcp_pose(pick_target, PICK, "pick")
            lift = solve_dls_tcp_pose(lift_target, LIFT, "lift")
            place_above = solve_dls_tcp_pose(place_above_target, LIFT, "place_above")
            place = solve_dls_tcp_pose(place_target, place_above["pose"], "place")
            self.approach_pose = approach["pose"]
            self.pick_pose = pick["pose"]
            self.lift_pose = lift["pose"]
            self.place_above_pose = place_above["pose"]
            self.place_pose = place["pose"]
            self.planner_mode = PLANNER_MODE
            self.planner_details = {
                "frame": IK_FRAME,
                "pick_target": pick_target,
                "approach_target": approach_target,
                "lift_target": lift_target,
                "place_above_target": place_above_target,
                "place_target": place_target,
                "tcp_grasp_xy_correction_m": TCP_GRASP_XY_CORRECTION,
                "tcp_place_xy_correction_m": TCP_PLACE_XY_CORRECTION,
                "approach_error_m": approach["position_error_m"],
                "pick_error_m": pick["position_error_m"],
                "lift_error_m": lift["position_error_m"],
                "place_above_error_m": place_above["position_error_m"],
                "place_error_m": place["position_error_m"],
                "approach_deviation_deg": approach["stable_deviation_deg"],
                "pick_deviation_deg": pick["stable_deviation_deg"],
                "lift_deviation_deg": lift["stable_deviation_deg"],
                "place_above_deviation_deg": place_above["stable_deviation_deg"],
                "place_deviation_deg": place["stable_deviation_deg"],
            }
        except Exception as exc:
            carb.log_warn(f"TCP differential IK planning failed, falling back to legacy bounded pose planner: {exc}")
            self.planner_mode = "legacy_bounded_workspace_pose_planner_fallback"
            self.planner_details = {"fallback_reason": repr(exc)}
            self.pick_pose = adaptive_pick_pose(perceived_xy)
            self.approach_pose = adaptive_pick_pose(perceived_xy)
            self.approach_pose[1:] = LIFT[1:]
            self.lift_pose = list(self.approach_pose)
            self.place_above_pose = PLACE_ABOVE
            self.place_pose = LOWER_PLACE
        if update_state:
            self.recovery_pose = RIGHT_READY
            set_arm_pose(self.stage, RIGHT_ARM_JOINTS, RIGHT_READY, update_state=True)
        else:
            self.recovery_pose = RIGHT_READY
            set_arm_pose(self.stage, RIGHT_ARM_JOINTS, self.recovery_pose)
        self.attempt += 1
        self.attempt_frame = 0
        self.lift_replanned_after_close = False
        self.phase = "prepare"
        self.attempts.append(
            {
                "attempt": self.attempt,
                "perceived_xy": perceived_xy,
                "perceived_xy_in_workspace": in_workspace(perceived_xy),
                "perceived_xy_in_pickup_workspace": in_pickup_workspace(perceived_xy),
                "pick_pose": self.pick_pose,
                "approach_pose": self.approach_pose,
                "lift_pose": self.lift_pose,
                "place_above_pose": self.place_above_pose,
                "place_pose": self.place_pose,
                "planner": self.planner_mode,
                "planner_details": self.planner_details,
            }
        )

    def prepare(self):
        if not self.stage or not self.stage.GetPrimAtPath("/yumi"):
            raise RuntimeError("Missing /yumi. Open the YuMi stage first.")
        if not in_pickup_workspace(self.initial_cube_xy):
            result = {
                "stage": "Autonomous pick-place with perception, planning, and recovery",
                "passed": False,
                "failure_reason": "initial_cube_outside_validated_pickup_workspace",
                "run_id": self.run_id,
                "initial_cube_xy": self.initial_cube_xy,
                "place_xy": PLACE_XY,
                "place_xy_tolerance_m": PLACE_XY_TOLERANCE,
                "pickup_workspace_x": PICKUP_WORKSPACE_X,
                "pickup_workspace_y": PICKUP_WORKSPACE_Y,
                "validated_pickup_area": VALIDATED_PICKUP_AREA,
            }
            OUT.write_text(json.dumps(result, indent=2))
            READY_OUT.write_text(json.dumps({"ready": False, "message": result["failure_reason"], **result}, indent=2))
            carb.log_warn(json.dumps(result))
            return
        self.reset_scene_for_next_play(stop_timeline=True)
        stream = omni.kit.app.get_app().get_update_event_stream()
        self.subscription = stream.create_subscription_to_pop(self.on_update, name="yumi_final_autonomous_pick_place")
        payload = {
            "ready": True,
            "message": "Press Play in Isaac UI to run final autonomous pick-place.",
            "run_id": self.run_id,
            "initial_cube_xy": self.initial_cube_xy,
            "randomize_initial_cube_xy": RANDOMIZE_INITIAL_CUBE_XY,
            "validated_pickup_area": VALIDATED_PICKUP_AREA,
            "place_xy": PLACE_XY,
            "max_attempts": MAX_ATTEMPTS,
            "perception": "scene_usd_transform",
            "planner": self.planner_mode,
            "planner_details": self.planner_details,
            "closed_loop_recovery": True,
            "carry_assist": False,
            "start_pose": "right_arm_ready_pose_then_perceived_cube_approach",
        }
        READY_OUT.write_text(json.dumps(payload, indent=2))
        carb.log_info(json.dumps(payload))

    def sample(self, reason):
        cube = world_translation(self.stage, CUBE_PATH)
        ref = finger_reference(self.stage)
        pad = ref[0] if ref else None
        metrics = grip_metrics(self.stage)
        payload = {
            "frame": self.frame,
            "attempt": self.attempt,
            "attempt_frame": self.attempt_frame,
            "phase": self.phase,
            "reason": reason,
            "cube_center": [float(cube[0]), float(cube[1]), float(cube[2])] if cube else None,
            "finger_pad_center": [float(pad[0]), float(pad[1]), float(pad[2])] if pad else None,
            "cube_to_pad_m": metrics.get("cube_to_pad_m"),
            "finger_imbalance_m": metrics.get("finger_imbalance_m"),
            "finger_distances_m": metrics.get("finger_distances_m"),
            "place_xy_error_m": xy_error(cube, PLACE_XY),
        }
        self.samples.append(payload)
        if self.attempts:
            self.attempts[-1].setdefault("samples", []).append(payload)

    def replan_lift_from_post_close_cube(self):
        if self.lift_replanned_after_close:
            return
        self.lift_replanned_after_close = True
        cube = world_translation(self.stage, CUBE_PATH)
        if cube is None:
            return
        actual_xy = [float(cube[0]), float(cube[1])]
        lift_target = [actual_xy[0], actual_xy[1], TCP_LIFT_Z]
        try:
            lift = solve_dls_tcp_pose(lift_target, self.pick_pose, "post_close_lift")
        except Exception as exc:
            carb.log_warn(f"Post-close lift replan failed; keeping original lift pose: {exc}")
            if self.attempts:
                self.attempts[-1].setdefault("post_close_lift_replan", []).append(
                    {"ok": False, "actual_cube_xy": actual_xy, "reason": repr(exc)}
                )
            return
        self.lift_pose = lift["pose"]
        self.planner_details.setdefault("post_close_lift_replan", []).append(
            {
                "actual_cube_xy": actual_xy,
                "lift_target": lift_target,
                "lift_error_m": lift["position_error_m"],
                "lift_deviation_deg": lift["stable_deviation_deg"],
            }
        )
        if self.attempts:
            self.attempts[-1]["lift_pose"] = self.lift_pose
            self.attempts[-1].setdefault("post_close_lift_replan", []).append(
                {
                    "ok": True,
                    "actual_cube_xy": actual_xy,
                    "lift_target": lift_target,
                    "lift_error_m": lift["position_error_m"],
                    "lift_deviation_deg": lift["stable_deviation_deg"],
                }
            )

    def attempt_pose(self):
        f = self.attempt_frame
        b0 = APPROACH_FRAMES
        b1 = b0 + DESCEND_FRAMES
        b2 = b1 + SETTLE_OPEN_FRAMES
        b3 = b2 + CLOSE_FRAMES
        b4 = b3 + LIFT_FRAMES
        b5 = b4 + TRANSPORT_FRAMES
        b6 = b5 + LOWER_FRAMES
        b7 = b6 + PLACE_HOLD_FRAMES
        b8 = b7 + RELEASE_FRAMES
        b9 = b8 + RETREAT_FRAMES

        if f < b0:
            self.phase = "approach_above_cube"
            alpha = smoothstep(f / float(max(1, APPROACH_FRAMES - 1)))
            return lerp_pose(self.recovery_pose, self.approach_pose, alpha), GRIPPER_OPEN
        if f < b1:
            self.phase = "descend_to_cube"
            alpha = smoothstep((f - b0) / float(max(1, DESCEND_FRAMES - 1)))
            return lerp_pose(self.approach_pose, self.pick_pose, alpha), GRIPPER_OPEN
        if f < b2:
            self.phase = "settle_open"
            return self.pick_pose, GRIPPER_OPEN
        if f < b3:
            self.phase = "close_gripper"
            alpha = smoothstep((f - b2) / float(max(1, CLOSE_FRAMES - 1)))
            return self.pick_pose, GRIPPER_OPEN + (GRIPPER_CLOSE - GRIPPER_OPEN) * alpha
        if f < b4:
            self.phase = "lift"
            self.replan_lift_from_post_close_cube()
            alpha = smoothstep((f - b3) / float(max(1, LIFT_FRAMES - 1)))
            return lerp_pose(self.pick_pose, self.lift_pose, alpha), GRIPPER_CLOSE
        if f < b5:
            self.phase = "transport"
            alpha = smoothstep((f - b4) / float(max(1, TRANSPORT_FRAMES - 1)))
            return lerp_pose(self.lift_pose, self.place_above_pose, alpha), GRIPPER_CLOSE
        if f < b6:
            self.phase = "lower_to_place"
            alpha = smoothstep((f - b5) / float(max(1, LOWER_FRAMES - 1)))
            return lerp_pose(self.place_above_pose, self.place_pose, alpha), GRIPPER_CLOSE
        if f < b7:
            self.phase = "place_hold"
            return self.place_pose, GRIPPER_CLOSE
        if f < b8:
            self.phase = "release_open"
            alpha = smoothstep((f - b7) / float(max(1, RELEASE_FRAMES - 1)))
            return self.place_pose, GRIPPER_CLOSE + (GRIPPER_PLACE_RELEASE - GRIPPER_CLOSE) * alpha
        if f < b9:
            self.phase = "retreat"
            alpha = smoothstep((f - b8) / float(max(1, RETREAT_FRAMES - 1)))
            if alpha < 0.45:
                gripper = GRIPPER_PLACE_RELEASE
            else:
                open_alpha = smoothstep((alpha - 0.45) / 0.55)
                gripper = GRIPPER_PLACE_RELEASE + (GRIPPER_OPEN - GRIPPER_PLACE_RELEASE) * open_alpha
            return lerp_pose(self.place_pose, self.place_above_pose, alpha), gripper
        self.phase = "final_settle"
        return self.place_above_pose, GRIPPER_OPEN

    def should_retry(self):
        cube = world_translation(self.stage, CUBE_PATH)
        metrics = grip_metrics(self.stage)
        dist = metrics.get("cube_to_pad_m")
        imbalance = metrics.get("finger_imbalance_m")
        if cube is None:
            return True, "missing_cube"
        err = xy_error(cube, PLACE_XY)
        if self.phase == "close_gripper" and self.attempt_frame > close_grip_check_frame():
            if dist is None or dist > BAD_GRIP_PAD_DISTANCE_M:
                return True, "no_centered_grip_after_close"
            if imbalance is not None and imbalance > BAD_GRIP_FINGER_IMBALANCE_M:
                return True, "side_contact_not_centered_grip"
        if self.phase == "lift" and self.attempt_frame > LIFT_GRIP_CHECK_FRAME:
            if cube[2] < MIN_LIFTED_CUBE_Z:
                return True, "cube_not_lifted"
            if dist is None or dist > BAD_GRIP_PAD_DISTANCE_M:
                return True, "lost_centered_grip_during_lift"
            if imbalance is not None and imbalance > BAD_GRIP_FINGER_IMBALANCE_M:
                return True, "side_contact_not_centered_grip"
        if (
            self.phase == "transport"
            and cube[2] < 0.060
            and self.attempt_frame > 260
            and (dist is None or dist > 0.035)
        ):
            return True, "cube_dropped_before_place"
        if (
            self.phase in ("lower_to_place", "place_hold")
            and cube[2] < 0.045
            and (err is None or err > 0.050)
            and (dist is None or dist > 0.035)
        ):
            return True, "cube_dropped_before_place"
        if self.phase == "final_settle":
            if cube[2] >= 0.055 or err is None or err >= PLACE_XY_TOLERANCE:
                if err is not None and err <= NEAR_PLACE_NO_REGRASP_RADIUS_M and cube[2] < 0.055:
                    return True, "near_target_but_outside_precision_tolerance"
                return True, "final_place_verification_failed"
            if dist is not None and dist <= 0.060:
                return True, "gripper_not_clear_after_release"
        return False, None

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
            self.ready_for_play = False
            self.sample("play_started")

        pose, gripper = self.attempt_pose()
        set_arm_pose(self.stage, RIGHT_ARM_JOINTS, pose)
        set_gripper(self.stage, gripper)

        if self.attempt_frame in phase_boundary_frames():
            self.sample("boundary")

        retry, reason = self.should_retry()
        if retry and self.phase != "final_settle":
            self.sample(reason)
            if self.attempt < MAX_ATTEMPTS:
                set_gripper(self.stage, GRIPPER_OPEN)
                self.plan_from_perception(update_state=False)
            else:
                self.finish(False, reason)
                return

        self.frame += 1
        self.attempt_frame += 1
        if self.attempt_frame >= total_task_frames():
            retry, reason = self.should_retry()
            if retry and self.attempt < MAX_ATTEMPTS:
                self.sample(reason)
                set_gripper(self.stage, GRIPPER_OPEN)
                self.plan_from_perception(update_state=False)
            else:
                self.finish(not retry, reason)

    def finish(self, passed, reason=None):
        self.done = True
        final_cube = world_translation(self.stage, CUBE_PATH)
        final_dist = cube_to_pad(self.stage)
        final_xy_error = xy_error(final_cube, PLACE_XY)
        result = {
            "stage": "Autonomous pick-place with perception, planning, and recovery",
            "passed": bool(passed),
            "failure_reason": reason,
            "run_id": self.run_id,
            "frames": self.frame,
            "attempts_used": self.attempt,
            "max_attempts": MAX_ATTEMPTS,
            "initial_cube_xy": self.initial_cube_xy,
            "randomize_initial_cube_xy": RANDOMIZE_INITIAL_CUBE_XY,
            "place_xy": PLACE_XY,
            "place_xy_tolerance_m": PLACE_XY_TOLERANCE,
            "workspace_x": WORKSPACE_X,
            "workspace_y": WORKSPACE_Y,
            "pickup_workspace_x": PICKUP_WORKSPACE_X,
            "pickup_workspace_y": PICKUP_WORKSPACE_Y,
            "validated_pickup_area": VALIDATED_PICKUP_AREA,
            "perception": "scene_usd_transform",
            "planner": self.planner_mode,
            "planner_details": self.planner_details,
            "closed_loop_recovery": True,
            "carry_assist": False,
            "physical_grasp_required": True,
            "start_pose": "right_arm_ready_pose_then_perceived_cube_approach",
            "final_cube_center": [float(final_cube[0]), float(final_cube[1]), float(final_cube[2])] if final_cube else None,
            "final_cube_to_pad_m": final_dist,
            "final_place_xy_error_m": final_xy_error,
            "attempts": self.attempts,
            "samples": self.samples,
        }
        OUT.write_text(json.dumps(result, indent=2))
        carb.log_info(f"Final autonomous pick-place finished: {json.dumps(result)}")


old = getattr(builtins, "_yumi_final_autonomous_pick_place", None)
if old is not None and getattr(old, "subscription", None) is not None:
    old.done = True
    try:
        old.subscription.unsubscribe()
    except Exception:
        pass
    old.subscription = None

builtins._yumi_final_autonomous_pick_place = FinalAutonomousPickPlace()
builtins._yumi_final_autonomous_pick_place.prepare()
