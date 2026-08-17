"""cuMotion autonomous pick/place with perception, contact, and recovery.

Run once in Isaac Script Editor or through the bridge, then press Play. This
script is intentionally a single visual/autonomy script, like Stage 4.

Capabilities:
- rendered RGB-D cube perception with calibrated world-to-base conversion
- bounded workspace planning from the perceived cube XY position
- physical gripper/contact grasping, no kinematic carry assist
- closed-loop retry if lift/transport/place verification fails
"""

import builtins
import importlib
import json
import math
import os
import random
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
importlib.invalidate_caches()
for _module_name in (
    "ideal_robotic_system.safety",
    "ideal_robotic_system.isaac_rgbd",
    "ideal_robotic_system.isaac_perception",
):
    if _module_name in sys.modules:
        importlib.reload(sys.modules[_module_name])

from ideal_robotic_system.safety import (
    CellSafetyInterlock,
    CellSafetyState,
    CommandSafetyGuard,
    SafetyPolicy,
)
from ideal_robotic_system.isaac_perception import CalibratedPerception
from ideal_robotic_system.camera_perception import RgbdCameraPerception
from ideal_robotic_system.isaac_rgbd import ChromaticCubeRgbdPoseEstimator, IsaacCameraFrameSource
from ideal_robotic_system.calibration import RigidTransform
from ideal_robotic_system.control import GripperPositionCommand, JointPositionCommand, RobotCommand
from ideal_robotic_system.isaac_control import IsaacJointDriveController
from ideal_robotic_system.planning import (
    CollisionPreflightPolicy,
    TcpTrajectorySample,
    validate_tcp_trajectory,
)
from ideal_robotic_system.dynamics import DynamicLimitPolicy, validate_joint_dynamics
from ideal_robotic_system.supervisor import SupervisorMode, SupervisorPolicy, TaskSupervisor
from ideal_robotic_system.perception import ObservationPolicy, PoseSensorModel, validate_observation
from ideal_robotic_system.task_sequence import PickPlaceSequence, SequenceConfig, minimum_jerk
from ideal_robotic_system.experiment_config import load_experiment_config
from ideal_robotic_system.link_collision import (
    LinkCollisionPolicy,
    LinkGeometrySample,
    LinkSphere,
    validate_link_trajectory,
)

import carb
import omni.kit.app
import omni.physx
import omni.timeline
import omni.usd
import numpy as np
from isaacsim.core.utils.rotations import lookat_to_quatf
from isaacsim.sensors.camera import Camera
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
EXPERIMENT_CONFIG_PATH = PROJECT_ROOT / "ideal_robotic_system_experiment_config.json"
YUMI_URDF_PATH = PROJECT_ROOT / "yumi" / "yumi_description" / "urdf" / "yumi.urdf"
RUNTIME_DIR = PROJECT_ROOT / ".runtime"
LULA_DESCRIPTOR_PATH = RUNTIME_DIR / "yumi_lula_right_arm_descriptor.yaml"
LULA_TCP_URDF_PATH = RUNTIME_DIR / "yumi_lula_right_arm_tcp.urdf"

CUBE_PATH = "/World/Hold_Test_Cube_35mm"
PLACE_MARKER_PATH = "/World/Final_Place_Target"
LEGACY_PLACE_MARKER_PATHS = (
    "/World/Stage4_Place_Target",
    "/World/Stage4B_Place_Target",
)
PERCEPTION_MARKER_PATH = "/World/Final_Perceived_Cube_Target"
MAT_PATH = "/World/yumi_gripper_hold_physics_material"
GROUND_PATH = "/World/defaultGroundPlane"
CAMERA_PATH = "/World/IdealSystemRgbdCamera"
CAMERA_RESOLUTION = (1920, 1440)
CAMERA_FREQUENCY_HZ = 20
CAMERA_FOCAL_LENGTH_MM = 2.7
CAMERA_WARMUP_FRAMES = 105
CAMERA_MAX_STARTUP_FRAMES = 180
CAMERA_POSITION = (0.340, -0.550, 0.350)
CAMERA_LOOK_AT = (0.340, -0.190, 0.0175)
CAMERA_UP_AXIS = (0.0, 0.0, 1.0)
CAMERA_WORLD_XY_SCALE = (1.1079033682, 0.8688934571)
CAMERA_WORLD_XY_OFFSET = (-0.0398301827, -0.0266868424)
CAMERA_WORLD_XY_AFFINE = (
    (0.9805127741, -0.0204210276, 0.0038708936),
    (0.0, 1.0417938515, 0.0040648671),
)
CUBE_DISPLAY_RGB = (0.0, 0.22, 1.0)


class RgbdPerceptionAdapter:
    """Accept the Isaac adapter's optional prim-path argument without using USD."""

    def __init__(self, perception):
        self.perception = perception

    def observe(self, object_id, _prim_path=None):
        return self.perception.observe(object_id)


CUBE_SIZE = 0.035
CUBE_MASS = 0.040
# Solid-cube inertia about each principal axis: (1/6) * mass * side^2.
CUBE_DIAGONAL_INERTIA = (CUBE_MASS * CUBE_SIZE * CUBE_SIZE) / 6.0
CONTACT_OFFSET = 0.0005
GROUND_CUBE_Z = CUBE_SIZE * 0.5

BASE_START_XY = [0.340, -0.200]
DEFAULT_INITIAL_CUBE_XY = [0.335, -0.185]
RANDOMIZE_INITIAL_CUBE_XY = True
DEFAULT_PLACE_XY = [0.365, -0.060]
PLACE_MARKER_HALF_SIZE_M = CUBE_SIZE * 0.5
# Runtime task goal. An existing /World/Final_Place_Target overrides the
# fallback, allowing the destination to be authored or moved in the USD scene.
PLACE_XY = list(DEFAULT_PLACE_XY)
# Broad perception/recovery envelope.  This must include near-target placement
# misses; the previous 0.325 m lower bound rejected a cube at x=0.3239 m
# immediately after should_retry() had classified it as recoverable.
WORKSPACE_X = [0.275, 0.430]
WORKSPACE_Y = [-0.285, -0.045]
PICKUP_WORKSPACE_X = [0.285, 0.430]
PICKUP_WORKSPACE_Y = [-0.280, -0.085]
QUALIFIED_PICKUP_POLYGON_XY = [
    [0.285, -0.200],
    [0.290, -0.250],
    [0.330, -0.280],
    [0.360, -0.280],
    [0.380, -0.265],
    [0.395, -0.250],
    [0.410, -0.230],
    [0.430, -0.185],
    [0.425, -0.160],
    [0.415, -0.130],
    [0.400, -0.110],
    [0.385, -0.090],
    [0.375, -0.085],
    [0.370, -0.085],
    [0.360, -0.085],
    [0.345, -0.090],
    [0.330, -0.110],
    [0.310, -0.130],
    [0.305, -0.140],
]
RANDOM_PICKUP_CORNERS_XY = [
    [0.330, -0.280], [0.360, -0.280], [0.395, -0.250], [0.430, -0.185],
    [0.370, -0.085], [0.345, -0.090], [0.305, -0.140], [0.285, -0.200],
]
VALIDATED_PICKUP_AREA = {
    "selection_policy": "uniform_random_choice_from_validated_corner_points_only",
    "validated_corner_points_xy_m": RANDOM_PICKUP_CORNERS_XY,
    "larger_planner_guard_x_range_m": PICKUP_WORKSPACE_X,
    "larger_planner_guard_y_range_m": PICKUP_WORKSPACE_Y,
    "excluded_or_marginal_regions": [
        "farther 5 mm-grid IK hull points beyond these lower corners remain outside qualified perception/planning coverage",
        "camera relocation was rejected; field of view was widened optically at the proven pose instead",
        "interior points are not used by the production randomizer",
    ],
    "random_spawn_points_xy_m": RANDOM_PICKUP_CORNERS_XY,
    "random_validation_summary": (
        "Dense 5 mm workspace screening followed by repeated physical frontier qualification; "
        "production randomization uses eight repeatedly validated boundary points."
    ),
}

OBSERVATION_POLICY = ObservationPolicy(
    expected_frame_id="yumi_base",
    maximum_age_s=0.5,
    minimum_confidence=0.9,
    workspace_x_m=tuple(WORKSPACE_X),
    workspace_y_m=tuple(WORKSPACE_Y),
    workspace_z_m=(0.0, 0.20),
)

WORLD_TO_YUMI_BASE = RigidTransform(
    source_frame="world",
    target_frame="yumi_base",
    translation_m=(0.0, 0.0, 0.0),
    rotation_xyzw=(0.0, 0.0, 0.0, 1.0),
)

POSE_SENSOR_MODEL = PoseSensorModel(
    position_noise_std_m=0.00015,
    latency_s=0.020,
    confidence=0.99,
)

PLANNER_MODE = "isaacsim_6_cumotion_graph_hybrid_contact"
LULA_DESCRIPTOR_VERSION = "yumi-right-arm-tcp-dls-v1"

RIGHT_READY = [-34.5, 20.0, -12.0, 20.0, -20.0, -20.0, 15.0]
LEFT_HOLD_AWAY = [45, -25, -25, 35, 20, 25, -15]

GRIPPER_OPEN = 0.035
GRIPPER_PLACE_RELEASE = 0.022
GRIPPER_RELEASE = GRIPPER_OPEN
# Reuse the stage-2 physically validated hold target.  The previous -0.008 m
# target over-closed a 35 mm cube and amplified lateral contact impulses.
GRIPPER_CLOSE = 0.0
PLACE_XY_TOLERANCE = 0.015
BAD_GRIP_PAD_DISTANCE_M = 0.045
BAD_GRIP_FINGER_IMBALANCE_M = 0.038
MIN_LIFTED_CUBE_Z = 0.050
LIFT_GRIP_CHECK_FRAME = 370
NEAR_PLACE_NO_REGRASP_RADIUS_M = 0.055

MAX_ATTEMPTS = 3
SUPERVISOR_POLICY = SupervisorPolicy(maximum_execution_frames=3000, maximum_attempts=MAX_ATTEMPTS)
APPROACH_FRAMES = 70
DESCEND_FRAMES = 65
SETTLE_OPEN_FRAMES = 25
CLOSE_FRAMES = 140
LIFT_FRAMES = 110
TRANSPORT_FRAMES = 130
LOWER_FRAMES = 95
PLACE_HOLD_FRAMES = 30
RELEASE_FRAMES = 120
RETREAT_FRAMES = 90
FINAL_SETTLE_FRAMES = 90

TASK_SEQUENCE = PickPlaceSequence(
    SequenceConfig(
        approach_frames=APPROACH_FRAMES,
        descend_frames=DESCEND_FRAMES,
        settle_open_frames=SETTLE_OPEN_FRAMES,
        close_frames=CLOSE_FRAMES,
        lift_frames=LIFT_FRAMES,
        transport_frames=TRANSPORT_FRAMES,
        lower_frames=LOWER_FRAMES,
        place_hold_frames=PLACE_HOLD_FRAMES,
        release_frames=RELEASE_FRAMES,
        retreat_frames=RETREAT_FRAMES,
        final_settle_frames=FINAL_SETTLE_FRAMES,
        gripper_open=GRIPPER_OPEN,
        gripper_closed=GRIPPER_CLOSE,
        gripper_place_release=GRIPPER_PLACE_RELEASE,
        control_period_s=1.0 / 60.0,
    )
)


def _sample_cumotion_rows(rows, alpha):
    alpha = min(max(float(alpha), 0.0), 1.0)
    scaled = alpha * (len(rows) - 1)
    lower = int(math.floor(scaled))
    upper = min(lower + 1, len(rows) - 1)
    blend = scaled - lower
    return [float(a) + (float(b) - float(a)) * blend for a, b in zip(rows[lower], rows[upper])]


class CumotionPickPlaceSequence:
    """Use cuMotion paths for free space and constrained motion for contact phases."""

    def __init__(self, constrained_sequence):
        self.constrained_sequence = constrained_sequence
        self.config = constrained_sequence.config
        self.free_space = {}

    def boundary_frames(self):
        return self.constrained_sequence.boundary_frames()

    def set_path(self, phase, samples_deg):
        self.free_space[phase] = [list(row) for row in samples_deg]

    def output(self, frame, recovery_pose, approach_pose, pick_pose, lift_pose, place_above_pose, place_pose, on_lift_start=lambda: None):
        output = self.constrained_sequence.output(
            frame, recovery_pose, approach_pose, pick_pose, lift_pose, place_above_pose, place_pose, on_lift_start
        )
        lengths = self.config.phase_lengths
        starts = []
        total = 0
        for length in lengths:
            starts.append(total)
            total += length
        if output.phase == "approach_above_cube" and output.phase in self.free_space:
            alpha = minimum_jerk((frame - starts[0]) / float(max(1, lengths[0] - 1)))
            output.arm_pose_deg = tuple(_sample_cumotion_rows(self.free_space[output.phase], alpha))
        elif output.phase == "transport" and output.phase in self.free_space:
            alpha = minimum_jerk((frame - starts[5]) / float(max(1, lengths[5] - 1)))
            output.arm_pose_deg = tuple(_sample_cumotion_rows(self.free_space[output.phase], alpha))
        return output


TASK_SEQUENCE = CumotionPickPlaceSequence(TASK_SEQUENCE)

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
MIN_VERTICAL_CLEARANCE_M = 3.0 * CUBE_SIZE
TCP_CONTACT_SETTLE_OFFSET_M = 0.0045
TCP_GRASP_XY_CORRECTION = [0.0, 0.0]
# Empirical tool/object correction, calibrated from repeated live
# physical-contact placement trials against the marker center.
TCP_PLACE_XY_CORRECTION = [0.0032, -0.0166]
IK_POSITION_TOLERANCE = 0.002
IK_ORIENTATION_TOLERANCE = 0.18
MAX_IK_DEVIATION_FROM_STABLE_DEG = 45.0
DLS_MAX_ITERATIONS = 80
DLS_STEP_LIMIT_RAD = 0.045
DLS_DAMPING = 0.035
DLS_ORIENTATION_WEIGHT_M_PER_RAD = 0.05
JOINT_LIMITS_DEG = [
    [-168.5, 168.5],
    [-143.5, 43.5],
    [-168.5, 168.5],
    [-123.5, 80.0],
    [-290.0, 290.0],
    [-88.0, 138.0],
    [-229.0, 229.0],
]

SAFETY_POLICY = SafetyPolicy(
    joint_limits_deg=tuple(tuple(limits) for limits in JOINT_LIMITS_DEG),
    gripper_limits_m=(-0.010, 0.040),
    max_joint_step_deg=4.0,
    max_gripper_step_m=0.002,
)

COLLISION_PREFLIGHT_POLICY = CollisionPreflightPolicy(
    workspace_x_m=(0.25, 0.45),
    workspace_y_m=(-0.30, 0.05),
    minimum_tcp_z_m=0.012,
    maximum_tcp_z_m=0.40,
    samples_per_segment=24,
)

DYNAMIC_LIMIT_POLICY = DynamicLimitPolicy(
    maximum_velocity_deg_s=(180.0, 180.0, 180.0, 180.0, 400.0, 400.0, 400.0),
    maximum_acceleration_deg_s2=(572.96,) * 7,
    maximum_jerk_deg_s3=(57295.8,) * 7,
    control_period_s=TASK_SEQUENCE.config.control_period_s,
)

RIGHT_ARM_COLLISION_FRAMES = (
    "yumi_link_1_r", "yumi_link_2_r", "yumi_link_3_r", "yumi_link_4_r",
    "yumi_link_5_r", "yumi_link_6_r", "yumi_link_7_r", "gripper_r_base",
)
RIGHT_ARM_COLLISION_RADII_M = (0.055, 0.050, 0.045, 0.045, 0.040, 0.035, 0.032, 0.040)
LINK_COLLISION_POLICY = LinkCollisionPolicy(
    minimum_clearance_m=0.002,
    table_z_m=0.0,
    excluded_self_pairs=tuple(
        (RIGHT_ARM_COLLISION_FRAMES[first], RIGHT_ARM_COLLISION_FRAMES[second])
        for first in range(len(RIGHT_ARM_COLLISION_FRAMES))
        for second in range(first + 1, min(len(RIGHT_ARM_COLLISION_FRAMES), first + 3))
    ),
)

PICK_GRIPPER_BASE_ROT = [
    [-0.9989916170757742, -0.04433440837686791, 0.007085848305170843],
    [-0.04431025093950915, 0.9990115793772711, 0.003530712648745478],
    [-0.0072353765630073395, 0.0032131766218787172, -0.9999686619199568],
]
ADAPTIVE_PICK_TILT_ANGLES_DEG = (2.0, 4.0, 6.0)
ADAPTIVE_PICK_TILT_AZIMUTHS_DEG = (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)


def _axis_angle_rotation(axis, angle_rad):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    c, s, t = math.cos(angle_rad), math.sin(angle_rad), 1.0 - math.cos(angle_rad)
    return np.array([
        [t*x*x+c, t*x*y-s*z, t*x*z+s*y],
        [t*x*y+s*z, t*y*y+c, t*y*z-s*x],
        [t*x*z-s*y, t*y*z+s*x, t*z*z+c],
    ], dtype=float)


def adaptive_pick_rotations():
    """Upright first, followed by deterministic small centred tilt fallbacks."""
    yield "upright", PICK_GRIPPER_BASE_ROT, 0.0, 0.0
    base = np.asarray(PICK_GRIPPER_BASE_ROT, dtype=float)
    for angle_deg in ADAPTIVE_PICK_TILT_ANGLES_DEG:
        for azimuth_deg in ADAPTIVE_PICK_TILT_AZIMUTHS_DEG:
            azimuth = math.radians(azimuth_deg)
            axis = [math.cos(azimuth), math.sin(azimuth), 0.0]
            rotation = (_axis_angle_rotation(axis, math.radians(angle_deg)) @ base).tolist()
            yield f"tilt_{angle_deg:g}deg_{azimuth_deg:g}az", rotation, angle_deg, azimuth_deg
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
    if not (
        PICKUP_WORKSPACE_X[0] - eps <= x <= PICKUP_WORKSPACE_X[1] + eps
        and PICKUP_WORKSPACE_Y[0] - eps <= y <= PICKUP_WORKSPACE_Y[1] + eps
    ):
        return False
    # Convex, counter-clockwise qualified quadrilateral.  A cross-product
    # guard avoids baking old horizontal-edge assumptions into future bounds.
    points = QUALIFIED_PICKUP_POLYGON_XY
    signs = []
    for index, start in enumerate(points):
        end = points[(index + 1) % len(points)]
        signs.append((end[0] - start[0]) * (y - start[1]) - (end[1] - start[1]) * (x - start[0]))
    return all(value >= -eps for value in signs) or all(value <= eps for value in signs)


def choose_initial_cube_xy():
    forced = load_experiment_config(EXPERIMENT_CONFIG_PATH).forced_initial_cube_xy
    if forced is not None:
        return [float(forced[0]), float(forced[1])]
    if not RANDOMIZE_INITIAL_CUBE_XY:
        return list(DEFAULT_INITIAL_CUBE_XY)
    return list(random.choice(RANDOM_PICKUP_CORNERS_XY))


def measured_world_to_yumi_base(stage):
    """Derive the live world-to-robot-base transform from the loaded USD stage."""
    prim = stage.GetPrimAtPath("/yumi")
    if not prim:
        raise RuntimeError("Cannot calibrate frames: missing /yumi")
    world_to_base = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()
    ).GetInverse()
    translation = world_to_base.ExtractTranslation()
    quaternion = world_to_base.ExtractRotation().GetQuat()
    imaginary = quaternion.GetImaginary()
    return RigidTransform(
        source_frame="world",
        target_frame="yumi_base",
        translation_m=tuple(float(translation[i]) for i in range(3)),
        rotation_xyzw=(
            float(imaginary[0]), float(imaginary[1]), float(imaginary[2]),
            float(quaternion.GetReal()),
        ),
    )


def setup_physics(stage, experiment_config=None):
    config = experiment_config or load_experiment_config(EXPERIMENT_CONFIG_PATH)
    if not stage.GetPrimAtPath("/physicsScene"):
        UsdPhysics.Scene.Define(stage, "/physicsScene")

    material = UsdShade.Material.Define(stage, MAT_PATH)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr().Set(float(config.static_friction))
    api.CreateDynamicFrictionAttr().Set(float(config.dynamic_friction))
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


def create_cube(stage, material, xy=None, experiment_config=None):
    config = experiment_config or load_experiment_config(EXPERIMENT_CONFIG_PATH)
    if xy is None:
        xy = DEFAULT_INITIAL_CUBE_XY
    if stage.GetPrimAtPath(CUBE_PATH):
        stage.RemovePrim(CUBE_PATH)
    cube = UsdGeom.Cube.Define(stage, CUBE_PATH)
    prim = cube.GetPrim()
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*config.cube_color_rgb)])
    set_translate(prim, [xy[0], xy[1], GROUND_CUBE_Z])
    set_scale(prim, [CUBE_SIZE, CUBE_SIZE, CUBE_SIZE])
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.RigidBodyAPI.Apply(prim)
    mass_api = UsdPhysics.MassAPI.Apply(prim)
    mass = float(config.cube_mass_kg)
    inertia = (mass * CUBE_SIZE * CUBE_SIZE) / 6.0
    mass_api.CreateMassAttr(mass)
    mass_api.CreateCenterOfMassAttr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    mass_api.CreateDiagonalInertiaAttr().Set(
        Gf.Vec3f(inertia, inertia, inertia)
    )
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
    return list(TASK_SEQUENCE.config.phase_lengths)


def phase_boundary_frames():
    return TASK_SEQUENCE.boundary_frames()


def total_task_frames():
    return TASK_SEQUENCE.config.total_frames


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


def _solve_dls_tcp_pose_once(target_position, target_rotation, seed_pose, label):
    import numpy as np

    solver = get_lula_ik_solver()
    target = np.array([float(value) for value in target_position], dtype=float)
    target_rot = np.array(target_rotation, dtype=float)
    q = np.array(deg_to_rad(seed_pose), dtype=float)
    q = clamp_pose_to_limits_rad(q)
    best_q = q.copy()
    best_err = float("inf")
    best_pos = None
    best_orientation_error = float("inf")
    h = 1e-4

    def rotation_vector(matrix):
        cosine = float(np.clip((np.trace(matrix) - 1.0) * 0.5, -1.0, 1.0))
        angle = float(np.arccos(cosine))
        skew = np.array(
            [matrix[2, 1] - matrix[1, 2], matrix[0, 2] - matrix[2, 0], matrix[1, 0] - matrix[0, 1]],
            dtype=float,
        )
        if angle < 1e-7:
            return 0.5 * skew
        return (angle / (2.0 * max(1e-8, math.sin(angle)))) * skew

    for _iteration in range(DLS_MAX_ITERATIONS):
        pos, rot = solver.compute_forward_kinematics(IK_FRAME, q)
        pos = np.array(pos, dtype=float)
        rot = np.array(rot, dtype=float)
        position_error = target - pos
        orientation_error = rotation_vector(target_rot @ rot.T)
        position_norm = float(np.linalg.norm(position_error))
        orientation_norm = float(np.linalg.norm(orientation_error))
        score = position_norm + DLS_ORIENTATION_WEIGHT_M_PER_RAD * orientation_norm
        if score < best_err:
            best_err = score
            best_q = q.copy()
            best_pos = pos.copy()
            best_orientation_error = orientation_norm
        if position_norm <= IK_POSITION_TOLERANCE and orientation_norm <= IK_ORIENTATION_TOLERANCE:
            break

        jacobian = np.zeros((6, len(q)), dtype=float)
        for joint_index in range(len(q)):
            q_hi = q.copy()
            q_lo = q.copy()
            q_hi[joint_index] += h
            q_lo[joint_index] -= h
            pos_hi, rot_hi = solver.compute_forward_kinematics(IK_FRAME, q_hi)
            pos_lo, rot_lo = solver.compute_forward_kinematics(IK_FRAME, q_lo)
            jacobian[:3, joint_index] = (np.array(pos_hi, dtype=float) - np.array(pos_lo, dtype=float)) / (2.0 * h)
            relative_rotation = np.array(rot_hi, dtype=float) @ np.array(rot_lo, dtype=float).T
            jacobian[3:, joint_index] = rotation_vector(relative_rotation) / (2.0 * h)

        weighted_jacobian = jacobian.copy()
        weighted_jacobian[3:, :] *= DLS_ORIENTATION_WEIGHT_M_PER_RAD
        error = np.concatenate((position_error, DLS_ORIENTATION_WEIGHT_M_PER_RAD * orientation_error))
        lhs = weighted_jacobian @ weighted_jacobian.T + (DLS_DAMPING**2) * np.eye(6)
        try:
            dq = weighted_jacobian.T @ np.linalg.solve(lhs, error)
        except Exception:
            dq = weighted_jacobian.T @ np.linalg.pinv(lhs) @ error
        dq_norm = float(np.linalg.norm(dq))
        if dq_norm > DLS_STEP_LIMIT_RAD:
            dq *= DLS_STEP_LIMIT_RAD / dq_norm
        q = clamp_pose_to_limits_rad(q + dq)

    pose = rad_to_deg(best_q)
    deviation = max_abs_joint_delta(pose, seed_pose)
    best_position_error = vector_distance(best_pos, target) if best_pos is not None else float("inf")
    ok = (
        best_position_error <= 0.006
        and best_orientation_error <= IK_ORIENTATION_TOLERANCE
        and deviation <= MAX_IK_DEVIATION_FROM_STABLE_DEG
    )
    if not ok:
        raise RuntimeError(
            f"6D DLS TCP IK failed for {label}: position_error_m={best_position_error:.4f}, "
            f"orientation_error_rad={best_orientation_error:.4f}, stable_deviation_deg={deviation:.1f}"
        )
    return {
        "ok": True,
        "pose": pose,
        "position_error_m": best_position_error,
        "orientation_error_rad": best_orientation_error,
        "target": [float(v) for v in target],
        "fk_position": [float(v) for v in best_pos] if best_pos is not None else None,
        "stable_deviation_deg": deviation,
    }


def solve_dls_tcp_pose(target_position, target_rotation, seed_pose, label):
    """Multi-start IK without phase-specific, hand-tuned joint configurations."""
    neutral = [(float(lo) + float(hi)) * 0.5 for lo, hi in JOINT_LIMITS_DEG]
    candidates = [
        ("preceding_configuration", list(seed_pose)),
        ("configured_safe_home", list(RIGHT_READY)),
        ("joint_limit_midpoint", neutral),
    ]
    # Deterministic basin search around home for the redundant shoulder/elbow
    # coordinates. These are generic offsets, not task- or phase-specific poses.
    for shoulder_delta in (-20.0, 0.0, 20.0):
        for elbow_delta in (-20.0, 0.0, 20.0):
            if shoulder_delta == 0.0 and elbow_delta == 0.0:
                continue
            candidate = list(RIGHT_READY)
            candidate[0] = clamp(candidate[0] + shoulder_delta, JOINT_LIMITS_DEG[0][0], JOINT_LIMITS_DEG[0][1])
            candidate[2] = clamp(candidate[2] + elbow_delta, JOINT_LIMITS_DEG[2][0], JOINT_LIMITS_DEG[2][1])
            candidates.append((f"home_basin_{shoulder_delta:+.0f}_{elbow_delta:+.0f}", candidate))
    solutions = []
    failures = []
    for source, candidate in candidates:
        try:
            solution = _solve_dls_tcp_pose_once(target_position, target_rotation, candidate, label)
        except Exception as exc:
            failures.append({"seed_source": source, "error": str(exc)})
            continue
        solution["seed_source"] = source
        solution["distance_from_preceding_deg"] = max_abs_joint_delta(solution["pose"], seed_pose)
        solutions.append(solution)
    if not solutions:
        raise RuntimeError(f"multi-start IK failed for {label}: {failures}")
    return min(
        solutions,
        key=lambda item: (
            item["distance_from_preceding_deg"],
            item["position_error_m"] + DLS_ORIENTATION_WEIGHT_M_PER_RAD * item["orientation_error_rad"],
        ),
    )


def world_translation(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return None
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()


def resolve_place_xy(stage):
    """Read the destination from the live USD target, with a startup fallback."""
    prim = stage.GetPrimAtPath(PLACE_MARKER_PATH)
    if not prim:
        return list(DEFAULT_PLACE_XY)
    mesh = UsdGeom.Mesh(prim)
    points = mesh.GetPointsAttr().Get() if mesh else None
    if points:
        centroid_local = sum((Gf.Vec3d(point) for point in points), Gf.Vec3d()) / len(points)
        centroid_world = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        ).Transform(centroid_local)
        return [float(centroid_world[0]), float(centroid_world[1])]
    target = world_translation(stage, PLACE_MARKER_PATH)
    return [float(target[0]), float(target[1])] if target is not None else list(DEFAULT_PLACE_XY)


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


def collision_preflight_joint_plan(poses):
    solver = get_lula_ik_solver()
    samples = []
    count = COLLISION_PREFLIGHT_POLICY.samples_per_segment
    for segment_name, start_pose, end_pose in poses:
        for index in range(count):
            fraction = index / float(max(1, count - 1))
            alpha = minimum_jerk(fraction)
            joint_pose = lerp_pose(start_pose, end_pose, alpha)
            position, _rotation = solver.compute_forward_kinematics(IK_FRAME, deg_to_rad(joint_pose))
            samples.append(
                TcpTrajectorySample(
                    segment=segment_name,
                    fraction=fraction,
                    position_m=tuple(float(value) for value in position),
                )
            )
    return validate_tcp_trajectory(samples, COLLISION_PREFLIGHT_POLICY)


def dynamic_preflight_joint_plan(recovery_pose, approach_pose, pick_pose, lift_pose, place_above_pose, place_pose):
    positions = []
    for frame in range(TASK_SEQUENCE.config.total_frames):
        output = TASK_SEQUENCE.output(
            frame, recovery_pose, approach_pose, pick_pose, lift_pose, place_above_pose, place_pose
        )
        positions.append(tuple(output.arm_pose_deg))
    return validate_joint_dynamics(positions, DYNAMIC_LIMIT_POLICY)


def link_collision_preflight_joint_plan(poses):
    solver = get_lula_ik_solver()
    samples = []
    for segment_name, start_pose, end_pose in poses:
        for index in range(12):
            fraction = index / 11.0
            joint_pose = lerp_pose(start_pose, end_pose, minimum_jerk(fraction))
            links = []
            for frame_name, radius in zip(RIGHT_ARM_COLLISION_FRAMES, RIGHT_ARM_COLLISION_RADII_M):
                position, _rotation = solver.compute_forward_kinematics(frame_name, deg_to_rad(joint_pose))
                links.append(LinkSphere(
                    link_name=frame_name,
                    center_m=tuple(float(value) for value in position),
                    radius_m=radius,
                ))
            samples.append(LinkGeometrySample(segment=segment_name, fraction=fraction, links=tuple(links)))
    return validate_link_trajectory(samples, LINK_COLLISION_POLICY)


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
        self.timeline_subscription = None
        self.pick_pose = list(RIGHT_READY)
        self.pick_rotation = PICK_GRIPPER_BASE_ROT
        self.pick_orientation_label = "upright"
        self.lift_pose = list(RIGHT_READY)
        self.approach_pose = list(RIGHT_READY)
        self.place_above_pose = list(RIGHT_READY)
        self.place_pose = list(RIGHT_READY)
        self.recovery_pose = RIGHT_READY
        self.planner_mode = PLANNER_MODE
        self.planner_details = {}
        self.phase = "prepare"
        self.camera_warmup_frame = 0
        self.camera_errors = []
        self.planning_startup_errors = []
        self.lift_replanned_after_close = False
        self.safety_guard = CommandSafetyGuard(SAFETY_POLICY)
        self.cell_safety_interlock = CellSafetyInterlock()
        self.cell_safety_state = CellSafetyState()
        self.safety_events = []
        self.experiment_config = load_experiment_config(EXPERIMENT_CONFIG_PATH)
        self.perception_calibration = measured_world_to_yumi_base(self.stage)
        self.camera = self.create_rgbd_camera()
        rgbd_perception = RgbdCameraPerception(
            IsaacCameraFrameSource(self.camera, frame_id="world"),
            ChromaticCubeRgbdPoseEstimator(
                self.camera,
                target_rgb=self.experiment_config.cube_color_rgb,
                world_xy_scale=CAMERA_WORLD_XY_SCALE,
                world_xy_offset=CAMERA_WORLD_XY_OFFSET,
                world_xy_affine=CAMERA_WORLD_XY_AFFINE,
            ),
        )
        self.perception = CalibratedPerception(
            RgbdPerceptionAdapter(rgbd_perception),
            calibration=self.perception_calibration,
        )
        self.robot_controller = IsaacJointDriveController(self.stage, RIGHT_ARM_JOINTS, GRIPPER_JOINTS)
        self.observations = []
        self.last_command_pose = list(RIGHT_READY)
        self.collision_preflight_reports = []
        self.dynamic_limit_reports = []
        self.link_collision_reports = []
        self.supervisor = TaskSupervisor(SUPERVISOR_POLICY)
        self.initial_cube_xy = choose_initial_cube_xy()
        self.run_id = f"final-{int(time.time() * 1000)}"

    def create_rgbd_camera(self):
        position = Gf.Vec3f(*CAMERA_POSITION)
        target = Gf.Vec3f(*CAMERA_LOOK_AT)
        orientation = lookat_to_quatf(target, position, Gf.Vec3f(*CAMERA_UP_AXIS))
        imaginary = orientation.GetImaginary()
        quaternion_wxyz = np.array([
            orientation.GetReal(), imaginary[0], imaginary[1], imaginary[2]
        ])
        camera = Camera(
            prim_path=CAMERA_PATH,
            position=np.asarray(CAMERA_POSITION, dtype=float),
            orientation=quaternion_wxyz,
            resolution=CAMERA_RESOLUTION,
            frequency=CAMERA_FREQUENCY_HZ,
        )
        camera.set_focal_length(CAMERA_FOCAL_LENGTH_MM)
        camera.set_world_pose(
            position=np.asarray(CAMERA_POSITION, dtype=float),
            orientation=quaternion_wxyz,
            camera_axes="usd",
        )
        camera.set_clipping_range(near_distance=0.01, far_distance=10.0)
        camera.initialize()
        camera.add_distance_to_image_plane_to_frame()
        return camera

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
        self.camera_warmup_frame = 0
        self.camera_errors = []
        self.planning_startup_errors = []
        self.lift_replanned_after_close = False
        self.safety_events = []
        self.observations = []
        self.last_command_pose = list(RIGHT_READY)
        self.collision_preflight_reports = []
        self.dynamic_limit_reports = []
        self.link_collision_reports = []
        self.supervisor.reset()
        self.initial_cube_xy = choose_initial_cube_xy()
        self.run_id = f"final-{int(time.time() * 1000)}"
        self.experiment_config = load_experiment_config(EXPERIMENT_CONFIG_PATH)
        material = setup_physics(self.stage, self.experiment_config)
        create_cube(self.stage, material, self.initial_cube_xy, self.experiment_config)
        # Remove obsolete Stage 4 destinations so the scene contains exactly
        # one visible placement target.
        for legacy_path in LEGACY_PLACE_MARKER_PATHS:
            if self.stage.GetPrimAtPath(legacy_path):
                self.stage.RemovePrim(legacy_path)
        # Move the destination without enlarging its footprint: the marker is
        # exactly one cube width (35 mm) square.
        create_square_marker(
            self.stage,
            PLACE_MARKER_PATH,
            DEFAULT_PLACE_XY,
            [0.0, 0.8, 0.2],
            half=PLACE_MARKER_HALF_SIZE_M,
        )
        PLACE_XY[:] = resolve_place_xy(self.stage)
        # Pickup comes from rendered RGB-D perception; do not visualize a
        # privileged pickup-location pad beneath the cube.
        if self.stage.GetPrimAtPath(PERCEPTION_MARKER_PATH):
            self.stage.RemovePrim(PERCEPTION_MARKER_PATH)
        set_arm_pose(self.stage, LEFT_ARM_JOINTS, LEFT_HOLD_AWAY, update_state=True)
        self.robot_controller.apply(
            RobotCommand(
                arm=JointPositionCommand(positions_deg=tuple(RIGHT_READY)),
                gripper=GripperPositionCommand(opening_m=GRIPPER_OPEN),
            ),
            update_state=True,
        )
        self.safety_guard.reset(RIGHT_READY, GRIPPER_OPEN)
        self.robot_controller.command_gripper(
            GripperPositionCommand(opening_m=GRIPPER_OPEN), update_state=True
        )
        self.ready_for_play = True
        self.supervisor.ready()

    def plan_from_perception(self, update_state=False):
        observation = self.perception.observe("pick_cube", CUBE_PATH)
        observation_decision = validate_observation(observation, OBSERVATION_POLICY)
        observation_record = {
            "observation": observation.model_dump(),
            "decision": observation_decision.model_dump(),
        }
        self.observations.append(observation_record)
        if not observation_decision.allowed:
            raise RuntimeError(f"Perception observation rejected: {observation_decision.reason}")
        perceived_xy = [float(observation.position_m[0]), float(observation.position_m[1])]
        self.current_perceived_xy = perceived_xy
        sync_lula_base_pose(self.stage)
        pick_tcp_xy = corrected_tcp_xy(perceived_xy)
        place_tcp_xy = corrected_place_tcp_xy(PLACE_XY)
        perceived_z = float(observation.position_m[2])
        pick_target = [pick_tcp_xy[0], pick_tcp_xy[1], perceived_z]
        approach_target = [pick_tcp_xy[0], pick_tcp_xy[1], perceived_z + MIN_VERTICAL_CLEARANCE_M]
        lift_target = list(approach_target)
        place_z = perceived_z + TCP_CONTACT_SETTLE_OFFSET_M
        place_above_target = [place_tcp_xy[0], place_tcp_xy[1], place_z + MIN_VERTICAL_CLEARANCE_M]
        place_target = [place_tcp_xy[0], place_tcp_xy[1], place_z]
        try:
            approach = solve_dls_tcp_pose(approach_target, LIFT_GRIPPER_BASE_ROT, self.recovery_pose, "approach")
            # Constrained descent is solved and executed as a Cartesian ladder.
            # A single approach-to-contact IK jump can miss a reachable nearby
            # solution basin at workspace boundaries.  Five-millimetre seeded
            # waypoints preserve the vertical task path and solver continuity.
            orientation_errors = []
            for orientation_label, pick_rotation, tilt_deg, tilt_azimuth_deg in adaptive_pick_rotations():
                try:
                    descent_solutions = []
                    descent_seed = list(approach["pose"])
                    descent_z = float(approach_target[2]) - 0.005
                    descent_index = 0
                    while descent_z > float(pick_target[2]) + 1e-6:
                        descent_index += 1
                        waypoint_target = [pick_target[0], pick_target[1], descent_z]
                        try:
                            solved = _solve_dls_tcp_pose_once(
                                waypoint_target, pick_rotation, descent_seed,
                                f"{orientation_label}_descent_{descent_index}",
                            )
                            solved["seed_source"] = "preceding_5mm_waypoint"
                        except Exception:
                            solved = solve_dls_tcp_pose(
                                waypoint_target, pick_rotation, descent_seed,
                                f"{orientation_label}_descent_{descent_index}_recovery",
                            )
                        descent_seed = list(solved["pose"])
                        descent_solutions.append(solved)
                        descent_z -= 0.005
                    pick = solve_dls_tcp_pose(pick_target, pick_rotation, descent_seed, f"pick_{orientation_label}")
                    lift = solve_dls_tcp_pose(lift_target, pick_rotation, pick["pose"], f"lift_{orientation_label}")
                    break
                except Exception as orientation_exc:
                    orientation_errors.append({"orientation": orientation_label, "error": str(orientation_exc)})
            else:
                raise RuntimeError(f"adaptive upright/small-tilt grasp failed: {orientation_errors}")
            descent_solutions.append(pick)
            self.descent_path = [list(approach["pose"])] + [list(item["pose"]) for item in descent_solutions]
            self.pick_rotation = pick_rotation
            self.pick_orientation_label = orientation_label
            place_above = solve_dls_tcp_pose(place_above_target, PLACE_GRIPPER_BASE_ROT, lift["pose"], "place_above")
            place = solve_dls_tcp_pose(place_target, PLACE_GRIPPER_BASE_ROT, place_above["pose"], "place")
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
                "approach_orientation_error_rad": approach["orientation_error_rad"],
                "pick_orientation_error_rad": pick["orientation_error_rad"],
                "lift_orientation_error_rad": lift["orientation_error_rad"],
                "place_above_orientation_error_rad": place_above["orientation_error_rad"],
                "place_orientation_error_rad": place["orientation_error_rad"],
                "approach_deviation_deg": approach["stable_deviation_deg"],
                "pick_deviation_deg": pick["stable_deviation_deg"],
                "lift_deviation_deg": lift["stable_deviation_deg"],
                "place_above_deviation_deg": place_above["stable_deviation_deg"],
                "place_deviation_deg": place["stable_deviation_deg"],
                "ik_seed_sources": {
                    "approach": approach.get("seed_source"),
                    "pick": pick.get("seed_source"),
                    "lift": lift.get("seed_source"),
                    "place_above": place_above.get("seed_source"),
                    "place": place.get("seed_source"),
                },
                "descent_strategy": "5_mm_seeded_cartesian_ik_then_smooth_constrained_execution",
                "descent_waypoint_count": len(self.descent_path),
                "pick_orientation_strategy": "upright_first_then_small_tilt_fallback",
                "selected_pick_orientation": orientation_label,
                "selected_pick_tilt_deg": tilt_deg,
                "selected_pick_tilt_azimuth_deg": tilt_azimuth_deg,
                "rejected_pick_orientations": orientation_errors,
            }
        except Exception as exc:
            self.planner_mode = "planning_failed_closed"
            self.planner_details = {"failure_reason": repr(exc)}
            raise RuntimeError(f"Sequential Cartesian IK failed: {exc}") from exc
        planned_segments = [
                ("recovery_to_approach", self.last_command_pose, self.approach_pose),
                ("approach_to_pick", self.approach_pose, self.pick_pose),
                ("pick_to_lift", self.pick_pose, self.lift_pose),
                ("lift_to_place_above", self.lift_pose, self.place_above_pose),
                ("place_above_to_place", self.place_above_pose, self.place_pose),
                ("place_to_retreat", self.place_pose, self.place_above_pose),
            ]
        preflight = collision_preflight_joint_plan(planned_segments)
        self.collision_preflight_reports.append(preflight.model_dump())
        if not preflight.allowed:
            raise RuntimeError(f"Collision preflight rejected plan: {preflight.reason}")
        dynamic_report = dynamic_preflight_joint_plan(
            self.last_command_pose,
            self.approach_pose,
            self.pick_pose,
            self.lift_pose,
            self.place_above_pose,
            self.place_pose,
        )
        self.dynamic_limit_reports.append(dynamic_report.model_dump())
        if not dynamic_report.allowed:
            raise RuntimeError(f"Dynamic-limit preflight rejected plan: {dynamic_report.reason}")
        link_report = link_collision_preflight_joint_plan(planned_segments)
        self.link_collision_reports.append(link_report.model_dump())
        if not link_report.allowed:
            raise RuntimeError(
                f"Full-link collision preflight rejected plan: {link_report.reason} "
                f"({link_report.link_a}, {link_report.link_b_or_obstacle})"
            )
        if update_state:
            self.recovery_pose = list(RIGHT_READY)
            self.robot_controller.command_arm(
                JointPositionCommand(positions_deg=tuple(RIGHT_READY)), update_state=True
            )
        else:
            self.recovery_pose = list(self.last_command_pose)
            self.robot_controller.command_arm(
                JointPositionCommand(positions_deg=tuple(self.recovery_pose))
            )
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
        timeline_events = self.timeline.get_timeline_event_stream()
        self.timeline_subscription = timeline_events.create_subscription_to_pop(
            self.on_timeline_event, name="yumi_final_autonomous_pick_place_timeline"
        )
        payload = {
            "ready": True,
            "message": "Press Play in Isaac UI; RGB-D will warm up before autonomous pick-place.",
            "run_id": self.run_id,
            "initial_cube_xy": self.initial_cube_xy,
            "randomize_initial_cube_xy": RANDOMIZE_INITIAL_CUBE_XY,
            "validated_pickup_area": VALIDATED_PICKUP_AREA,
            "experiment_conditions": self.experiment_config.model_dump(),
            "place_xy": PLACE_XY,
            "max_attempts": MAX_ATTEMPTS,
            "perception": "rendered_rgbd_blue_cube_pose_estimator",
            "camera": {
                "prim_path": CAMERA_PATH,
                "resolution": CAMERA_RESOLUTION,
                "frequency_hz": CAMERA_FREQUENCY_HZ,
                "focal_length_mm": CAMERA_FOCAL_LENGTH_MM,
                "warmup_frames": CAMERA_WARMUP_FRAMES,
                "position_world_m": CAMERA_POSITION,
                "look_at_world_m": CAMERA_LOOK_AT,
            },
            "perception_calibration": {
                **self.perception_calibration.model_dump(),
                "method": "live_usd_robot_base_frame_measurement",
            },
            "observation_policy": OBSERVATION_POLICY.model_dump(),
            "planner": self.planner_mode,
            "planner_details": self.planner_details,
            "closed_loop_recovery": True,
            "carry_assist": False,
            "start_pose": "right_arm_ready_pose_then_perceived_cube_approach",
            "supervisor_policy": SUPERVISOR_POLICY.model_dump(),
        }
        READY_OUT.write_text(json.dumps(payload, indent=2))
        carb.log_info(json.dumps(payload))

    def on_timeline_event(self, event):
        """Make Stop an explicit boundary between autonomous runs."""
        if event.type != int(omni.timeline.TimelineEventType.STOP):
            return
        self.was_playing = False
        self.reset_scene_for_next_play(stop_timeline=False)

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
        lift_target = [actual_xy[0], actual_xy[1], float(cube[2]) + MIN_VERTICAL_CLEARANCE_M]
        try:
            lift = solve_dls_tcp_pose(lift_target, self.pick_rotation, self.pick_pose, "post_close_lift")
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
        lift_start = APPROACH_FRAMES + DESCEND_FRAMES + SETTLE_OPEN_FRAMES + CLOSE_FRAMES
        lift_end = lift_start + LIFT_FRAMES
        if lift_start <= self.attempt_frame < lift_end:
            self.replan_lift_from_post_close_cube()
        output = TASK_SEQUENCE.output(
            self.attempt_frame,
            self.recovery_pose,
            self.approach_pose,
            self.pick_pose,
            self.lift_pose,
            self.place_above_pose,
            self.place_pose,
        )
        self.phase = output.phase
        return list(output.arm_pose_deg), output.gripper_target_m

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
            # Pause is resumable.  STOP is handled by on_timeline_event().
            return
        if self.done:
            return
        if not self.was_playing:
            self.was_playing = True
            if not self.ready_for_play:
                self.reset_scene_for_next_play(stop_timeline=False)
        if not self.started:
            self.ready_for_play = False
            self.phase = "camera_warmup"
            self.camera_warmup_frame += 1
            if self.camera_warmup_frame < CAMERA_WARMUP_FRAMES:
                return
            observations_before_plan = len(self.observations)
            try:
                self.plan_from_perception(update_state=False)
            except Exception as exc:
                message = repr(exc)
                # A valid observation followed by IK/preflight failure is a
                # planning retry, not a camera startup failure.
                errors = (
                    self.planning_startup_errors
                    if len(self.observations) > observations_before_plan
                    else self.camera_errors
                )
                if not errors or errors[-1]["error"] != message:
                    errors.append({
                        "update_frame": self.camera_warmup_frame,
                        "error": message,
                    })
                if self.camera_warmup_frame < CAMERA_MAX_STARTUP_FRAMES:
                    return
                carb.log_error(f"RGB-D startup perception failed safely: {exc}")
                self.finish(False, f"rgbd_startup_failed:{exc}")
                self.timeline.pause()
                return
            self.started = True
            self.supervisor.start()
            self.sample("rgbd_ready_and_play_started")
            return

        if not self.supervisor.check_runtime(self.frame, self.attempt):
            self.finish(False, self.supervisor.faults[-1].code)
            self.timeline.pause()
            return

        cell_safety = self.cell_safety_interlock.check(self.cell_safety_state)
        if not cell_safety.allowed:
            self.safety_events.append({
                "frame": self.frame,
                "attempt": self.attempt,
                "phase": self.phase,
                "reason": cell_safety.reason,
                "layer": "simulated_cell_safety_interlock",
            })
            self.finish(False, f"cell_safety_interlock:{cell_safety.reason}")
            self.timeline.pause()
            return

        pose, gripper = self.attempt_pose()
        safety = self.safety_guard.accept(pose, gripper)
        if not safety.allowed:
            event = {
                "frame": self.frame,
                "attempt": self.attempt,
                "phase": self.phase,
                "reason": safety.reason,
                "joint_index": safety.joint_index,
                "value": safety.value,
            }
            self.safety_events.append(event)
            carb.log_error(f"YuMi application safety interlock: {json.dumps(event)}")
            self.finish(False, f"application_safety_interlock:{safety.reason}")
            self.timeline.pause()
            return
        command = RobotCommand(
            arm=JointPositionCommand(positions_deg=tuple(pose)),
            gripper=GripperPositionCommand(opening_m=gripper),
        )
        self.robot_controller.apply(command)
        self.last_command_pose = list(pose)

        if self.attempt_frame in phase_boundary_frames():
            self.sample("boundary")

        retry, reason = self.should_retry()
        if retry and self.phase != "final_settle":
            self.sample(reason)
            if self.attempt < MAX_ATTEMPTS:
                self.robot_controller.command_gripper(GripperPositionCommand(opening_m=GRIPPER_OPEN))
                self.safety_guard.reset(self.last_command_pose, GRIPPER_OPEN)
                try:
                    self.plan_from_perception(update_state=False)
                except Exception as exc:
                    carb.log_error(f"Recovery perception failed safely: {exc}")
                    self.finish(False, f"perception_recovery_rejected:{exc}")
                    self.timeline.pause()
                    return
            else:
                self.finish(False, reason)
                return

        self.frame += 1
        self.attempt_frame += 1
        if self.attempt_frame >= total_task_frames():
            retry, reason = self.should_retry()
            if retry and self.attempt < MAX_ATTEMPTS:
                self.sample(reason)
                self.robot_controller.command_gripper(GripperPositionCommand(opening_m=GRIPPER_OPEN))
                self.safety_guard.reset(self.last_command_pose, GRIPPER_OPEN)
                try:
                    self.plan_from_perception(update_state=False)
                except Exception as exc:
                    carb.log_error(f"Recovery perception failed safely: {exc}")
                    self.finish(False, f"perception_recovery_rejected:{exc}")
                    self.timeline.pause()
                    return
            else:
                self.finish(not retry, reason)

    def finish(self, passed, reason=None):
        self.done = True
        if passed:
            self.supervisor.succeed()
        elif self.supervisor.mode != SupervisorMode.FAULTED:
            self.supervisor.fault(
                code=str(reason or "task_failed"),
                message=str(reason or "Task verification failed"),
                frame=self.frame,
                attempt=self.attempt,
            )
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
            "qualified_pickup_polygon_xy": QUALIFIED_PICKUP_POLYGON_XY,
            "validated_pickup_area": VALIDATED_PICKUP_AREA,
            "experiment_conditions": self.experiment_config.model_dump(),
            "perception": "rendered_rgbd_blue_cube_pose_estimator",
            "camera": {
                "prim_path": CAMERA_PATH,
                "resolution": CAMERA_RESOLUTION,
                "frequency_hz": CAMERA_FREQUENCY_HZ,
                "focal_length_mm": CAMERA_FOCAL_LENGTH_MM,
                "warmup_frames": CAMERA_WARMUP_FRAMES,
                "startup_update_frames": self.camera_warmup_frame,
                "position_world_m": CAMERA_POSITION,
                "look_at_world_m": CAMERA_LOOK_AT,
                "startup_errors": self.camera_errors,
            },
            "planning_startup_errors": self.planning_startup_errors,
            "perception_calibration": {
                **self.perception_calibration.model_dump(),
                "method": "live_usd_robot_base_frame_measurement",
            },
            "observation_policy": OBSERVATION_POLICY.model_dump(),
            "observations": self.observations,
            "planner": self.planner_mode,
            "planner_details": self.planner_details,
            "closed_loop_recovery": True,
            "carry_assist": False,
            "physical_grasp_required": True,
            "application_safety_policy": {
                "joint_limits_deg": SAFETY_POLICY.joint_limits_deg,
                "gripper_limits_m": SAFETY_POLICY.gripper_limits_m,
                "max_joint_step_deg": SAFETY_POLICY.max_joint_step_deg,
                "max_gripper_step_m": SAFETY_POLICY.max_gripper_step_m,
                "safety_rated": False,
            },
            "cell_safety_state": self.cell_safety_state.model_dump(),
            "cell_safety_layer": "simulation_only_not_safety_rated",
            "safety_events": self.safety_events,
            "robot_controller_adapter": "IsaacJointDriveController",
            "robot_command_count": self.robot_controller.command_count,
            "collision_preflight_policy": COLLISION_PREFLIGHT_POLICY.model_dump(),
            "collision_preflight_reports": self.collision_preflight_reports,
            "link_collision_policy": LINK_COLLISION_POLICY.model_dump(),
            "link_collision_reports": self.link_collision_reports,
            "dynamic_limit_policy": DYNAMIC_LIMIT_POLICY.model_dump(),
            "dynamic_limit_reports": self.dynamic_limit_reports,
            "supervisor_policy": SUPERVISOR_POLICY.model_dump(),
            "supervisor": self.supervisor.snapshot(self.frame, self.attempt).model_dump(mode="json"),
            "trajectory_profile": "sampled_quintic_minimum_jerk",
            "trajectory_control_period_s": TASK_SEQUENCE.config.control_period_s,
            "trajectory_phase_durations_s": TASK_SEQUENCE.config.phase_durations_s,
            "start_pose": "right_arm_ready_pose_then_perceived_cube_approach",
            "final_cube_center": [float(final_cube[0]), float(final_cube[1]), float(final_cube[2])] if final_cube else None,
            "final_cube_to_pad_m": final_dist,
            "final_place_xy_error_m": final_xy_error,
            "attempts": self.attempts,
            "samples": self.samples,
        }
        OUT.write_text(json.dumps(result, indent=2))
        carb.log_info(f"Final autonomous pick-place finished: {json.dumps(result)}")


CUMOTION_DIR = RUNTIME_DIR / "cumotion_yumi_right_arm"
CUMOTION_URDF = CUMOTION_DIR / "robot.urdf"
CUMOTION_XRDF = CUMOTION_DIR / "robot.xrdf"


def cumotion_xrdf_text():
    defaults = dict(zip(RIGHT_ARM_URDF_JOINTS, deg_to_rad(RIGHT_READY)))
    default_lines = [f"  {name}: {value:.10f}" for name, value in defaults.items()]
    for name in LEFT_ARM_URDF_JOINTS:
        default_lines.append(f"  {name}: 0.0")
    # Mimic joints are auxiliary cuMotion coordinates and cannot have defaults.
    for name in ("gripper_r_joint", "gripper_l_joint"):
        default_lines.append(f"  {name}: 0.025")
    joints = "\n".join(f'    - "{name}"' for name in RIGHT_ARM_URDF_JOINTS)
    return f"""format: xrdf
format_version: 2.0

default_joint_positions:
{chr(10).join(default_lines)}

cspace:
  joint_names:
{joints}
  acceleration_limits: [4.0, 4.0, 5.0, 5.0, 6.0, 6.0, 6.0]
  jerk_limits: [400.0, 400.0, 500.0, 500.0, 600.0, 600.0, 600.0]

tool_frames: ["{IK_FRAME}"]

world_collision:
  geometry: "yumi_right_arm_spheres"

geometry:
  yumi_right_arm_spheres:
    spheres:
      yumi_link_1_r:
        - center: [0.0, 0.0, 0.05]
          radius: 0.035
      yumi_link_3_r:
        - center: [0.0, 0.0, 0.04]
          radius: 0.035
      yumi_link_5_r:
        - center: [0.0, 0.0, 0.03]
          radius: 0.030
      yumi_link_7_r:
        - center: [0.0, 0.0, 0.02]
          radius: 0.025
      gripper_r_base:
        - center: [0.0, 0.0, 0.015]
          radius: 0.022
"""


def write_cumotion_assets():
    CUMOTION_DIR.mkdir(parents=True, exist_ok=True)
    CUMOTION_URDF.write_text(yumi_tcp_urdf_text(), encoding="utf-8")
    CUMOTION_XRDF.write_text(cumotion_xrdf_text(), encoding="utf-8")


class FinalAutonomousPickPlaceCumotion(FinalAutonomousPickPlace):
    """Single production application using cuMotion for free-space planning."""

    def __init__(self):
        self.cumotion_robot = None
        self.cumotion_world = None
        self.cumotion_planner = None
        self.cumotion_diagnostics = {"initialized": False, "planned_segments": []}
        super().__init__()
        self.planner_mode = PLANNER_MODE

    def ensure_cumotion(self):
        if self.cumotion_planner is not None:
            return
        write_cumotion_assets()
        from isaacsim.robot_motion.cumotion import CumotionWorldInterface, GraphBasedMotionPlanner, load_cumotion_robot

        self.cumotion_robot = load_cumotion_robot(CUMOTION_DIR)
        self.cumotion_world = CumotionWorldInterface(visualize_debug_prims=False)
        self.cumotion_planner = GraphBasedMotionPlanner(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.cumotion_world,
            tool_frame=IK_FRAME,
        )
        self.cumotion_diagnostics.update({
            "initialized": True,
            "extension": "isaacsim.robot_motion.cumotion",
            "algorithm": "GraphBasedMotionPlanner",
            "controlled_joints": list(self.cumotion_robot.controlled_joint_names),
            "xrdf": str(CUMOTION_XRDF),
            "contact_strategy": "constrained descend/lift/lower; physics grasp; cuMotion free-space approach/transport",
        })

    def plan_cumotion_segment(self, name, start_deg, goal_deg):
        self.ensure_cumotion()
        path = self.cumotion_planner.plan_to_cspace_target(deg_to_rad(start_deg), deg_to_rad(goal_deg))
        if path is None:
            raise RuntimeError(f"cuMotion failed to plan {name}")
        waypoint_count = path.get_waypoints_count()
        trajectory = path.to_minimal_time_joint_trajectory(
            max_velocities=[0.55] * 7,
            max_accelerations=[1.2] * 7,
            robot_joint_space=list(self.cumotion_robot.controlled_joint_names),
            active_joints=list(self.cumotion_robot.controlled_joint_names),
        )
        sample_count = max(24, waypoint_count * 8)
        samples = []
        for index in range(sample_count):
            time_s = trajectory.duration * index / float(sample_count - 1)
            state = trajectory.get_target_state(time_s)
            samples.append(rad_to_deg(state.joints.positions.numpy().flatten()))
        self.cumotion_diagnostics["planned_segments"].append({
            "name": name,
            "waypoint_count": waypoint_count,
            "sample_count": sample_count,
            "duration_s": trajectory.duration,
        })
        return samples

    def plan_from_perception(self, update_state=False):
        self.ensure_cumotion()
        # A stopped/restarted run has new perceived targets.  Never let the
        # generic preflight below evaluate cuMotion samples cached for the
        # previous run; their endpoints can be discontinuous with the new IK
        # solution and falsely trip velocity/acceleration limits.
        TASK_SEQUENCE.free_space.clear()
        super().plan_from_perception(update_state=update_state)
        self.planner_mode = PLANNER_MODE
        TASK_SEQUENCE.set_path(
            "approach_above_cube",
            self.plan_cumotion_segment("recovery_to_approach", self.recovery_pose, self.approach_pose),
        )
        self._cumotion_transport_pending = True
        self.planner_details["cumotion"] = self.cumotion_diagnostics

    def replan_lift_from_post_close_cube(self):
        super().replan_lift_from_post_close_cube()
        if getattr(self, "_cumotion_transport_pending", False):
            TASK_SEQUENCE.set_path(
                "transport",
                self.plan_cumotion_segment("loaded_transport", self.lift_pose, self.place_above_pose),
            )
            self._cumotion_transport_pending = False
            self.planner_details["cumotion"] = self.cumotion_diagnostics

    def finish(self, passed, reason=None):
        super().finish(passed, reason)
        try:
            result = json.loads(OUT.read_text(encoding="utf-8"))
        except Exception:
            return
        result["script"] = "final_autonomous_pick_place.py"
        result["planner"] = self.planner_mode
        result["cumotion_diagnostics"] = self.cumotion_diagnostics
        result["trajectory_profile"] = "cumotion_graph_minimal_time_free_space_plus_constrained_contact_phases"
        OUT.write_text(json.dumps(result, indent=2), encoding="utf-8")


old = getattr(builtins, "_yumi_final_autonomous_pick_place", None)
if old is not None and getattr(old, "subscription", None) is not None:
    old.done = True
    try:
        old.subscription.unsubscribe()
    except Exception:
        pass
    old.subscription = None
if old is not None and getattr(old, "timeline_subscription", None) is not None:
    try:
        old.timeline_subscription.unsubscribe()
    except Exception:
        pass
    old.timeline_subscription = None
if old is not None and getattr(old, "camera", None) is not None:
    try:
        old.camera.destroy()
    except Exception:
        pass
builtins._yumi_final_autonomous_pick_place = FinalAutonomousPickPlaceCumotion()
builtins._yumi_final_autonomous_pick_place.prepare()
