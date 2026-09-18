"""Shared cuMotion single-arm pick/place with perception and recovery.

Run once in Isaac Script Editor or through the connector, then press Play. This
script is intentionally a single visual/autonomy script, like Stage 4.

Capabilities:
- rendered RGB-D cube perception with calibrated world-to-base conversion
- bounded workspace planning from the perceived cube XY position
- physical gripper/contact grasping, no kinematic carry assist
- closed-loop retry if lift/transport/place verification fails
"""

import importlib
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parents[2]
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
importlib.invalidate_caches()
from project_paths import discover_project_root, resolve_yumi_asset
from pick_place.arm_profile import get_arm_profile
from pick_place.configuration import load_production_config
from pick_place.kinematics import vector_distance
from pick_place.runtime_state import runtime_state
from pick_place.policies import (
    VerificationTiming,
    build_verification_policy,
)
from pick_place.isaac import collision as collision_checks
from pick_place.isaac.yumi_geometry import build_yumi_arm_geometry
from pick_place.isaac.controller_factory import (
    ControllerFactory,
    ControllerFactoryInputs,
    gripper_command as build_gripper_command,
)
from pick_place.isaac.activation import activate_selected_controller
from pick_place.isaac.lifecycle import ControllerLifecycle, LifecycleConfig
from pick_place.isaac.execution import ExecutionConfig, ExecutionCoordinator
from pick_place.workspace import (
    is_qualified_spawn_xy_m, load_qualified_workspace,
    qualified_workspace_bounds_m,
)

for _module_name in (
    "pick_place.core.safety",
    "pick_place.core.link_collision",
    "pick_place.isaac.rgbd",
    "pick_place.isaac.usd_perception",
    "pick_place.isaac.camera_defaults",
):
    if _module_name in sys.modules:
        importlib.reload(sys.modules[_module_name])

from pick_place.core.safety import (
    CellSafetyInterlock,
    CellSafetyState,
    CommandSafetyGuard,
)
from pick_place.core.control import JointPositionCommand
from pick_place.isaac.control import IsaacJointDriveController
from pick_place.core.supervisor import TaskSupervisor
from pick_place.core.perception import validate_observation
from pick_place.isaac.camera_defaults import (
    CAMERA_PATH, CAMERA_RESOLUTION, CAMERA_FREQUENCY_HZ,
    CAMERA_FOCAL_LENGTH_MM, CAMERA_WARMUP_FRAMES, CAMERA_MAX_STARTUP_FRAMES,
)

import carb
import omni.timeline
import omni.usd


PROJECT_ROOT = discover_project_root(__file__)
RUNTIME_STATE = runtime_state()
ARM_NAME = str(RUNTIME_STATE.requested_backend_arm or "").lower()
if ARM_NAME not in ("left", "right"):
    raise RuntimeError("Shared production backend requires an explicit left/right arm selection")
IS_LEFT_ARM = ARM_NAME == "left"
ARM_PROFILE = get_arm_profile(ARM_NAME)
YUMI_GEOMETRY = build_yumi_arm_geometry(ARM_NAME)
ACTIVE_SUFFIX = YUMI_GEOMETRY.active_suffix
PRODUCTION_BACKEND_API_VERSION = 17
RUNTIME_DIR = PROJECT_ROOT / ".runtime"
RESULT_DIR = RUNTIME_DIR / "results"
RESULT_DIR.mkdir(parents=True, exist_ok=True)
OUT = RESULT_DIR / f"final_autonomous_pick_place_{ARM_NAME}_result.json"
READY_OUT = RESULT_DIR / f"final_autonomous_pick_place_{ARM_NAME}_ready.json"
YUMI_URDF_PATH = resolve_yumi_asset(
    "yumi_description/urdf/yumi.urdf", project_root=PROJECT_ROOT
)
LULA_DESCRIPTOR_PATH = RUNTIME_DIR / f"yumi_lula_{ARM_NAME}_arm_descriptor.yaml"
LULA_TCP_URDF_PATH = RUNTIME_DIR / f"yumi_lula_{ARM_NAME}_arm_tcp.urdf"
PRODUCTION_CONFIG = load_production_config()
CUBE_CONFIG = PRODUCTION_CONFIG.shared.cube
GRIPPER_CONFIG = PRODUCTION_CONFIG.shared.gripper
SEQUENCE_CONFIG = PRODUCTION_CONFIG.shared.task_sequence
VERIFICATION_CONFIG = PRODUCTION_CONFIG.shared.verification
COLLISION_CONFIG = PRODUCTION_CONFIG.shared.collision
PLANNING_CONFIG = PRODUCTION_CONFIG.shared.planning

CUBE_PATH = "/World/Hold_Test_Cube_35mm"
PLACE_MARKER_PATH = "/World/Final_Place_Target"
PERCEPTION_MARKER_PATH = "/World/Final_Perceived_Cube_Target"


CUBE_SIZE = CUBE_CONFIG.size_m
GROUND_CUBE_Z = CUBE_SIZE * 0.5

# One physically validated destination shared by both production arms.
DEFAULT_PLACE_XY = list(PRODUCTION_CONFIG.shared.placement_target_xy_m)
PLACE_MARKER_HALF_SIZE_M = CUBE_SIZE * 0.5
# Runtime task goal. An existing /World/Final_Place_Target overrides the
# fallback, allowing the destination to be authored or moved in the USD scene.
PLACE_XY = list(DEFAULT_PLACE_XY)
QUALIFIED_WORKSPACE = load_qualified_workspace(ARM_NAME)
PICKUP_WORKSPACE_X, PICKUP_WORKSPACE_Y = map(list, qualified_workspace_bounds_m(ARM_NAME))
# Joint-space motion between qualified endpoints can make the TCP bow slightly
# beyond their XY envelope. This guard is not a pickup qualification boundary;
# retain enough transit margin to avoid rejecting measured workspace points.
PLANNER_TRANSIT_MARGIN_M = COLLISION_CONFIG.planner_transit_margin_m
WORKSPACE_X = [min(PICKUP_WORKSPACE_X[0], PLACE_XY[0]) - PLANNER_TRANSIT_MARGIN_M,
               max(PICKUP_WORKSPACE_X[1], PLACE_XY[0]) + PLANNER_TRANSIT_MARGIN_M]
WORKSPACE_Y = [min(PICKUP_WORKSPACE_Y[0], PLACE_XY[1]) - PLANNER_TRANSIT_MARGIN_M,
               max(PICKUP_WORKSPACE_Y[1], PLACE_XY[1]) + PLANNER_TRANSIT_MARGIN_M]
VALIDATED_PICKUP_AREA = {
    "selection_policy": "uniform_random_choice_from_eroded_qualified_workspace_interior",
    "qualified_cell_count": len(QUALIFIED_WORKSPACE.qualified_cells),
    "grid_step_m": QUALIFIED_WORKSPACE.grid_step_m,
    "uniform_sampling_step_m": QUALIFIED_WORKSPACE.uniform_sampling_step_m,
    "workspace_dataset": getattr(PRODUCTION_CONFIG.arms, ARM_NAME).qualified_workspace_dataset,
    "larger_planner_guard_x_range_m": PICKUP_WORKSPACE_X,
    "larger_planner_guard_y_range_m": PICKUP_WORKSPACE_Y,
}

PLANNER_MODE = "isaacsim_6_cumotion_graph_hybrid_contact"

SERVICES = ControllerFactory(ControllerFactoryInputs(
    arm_name=ARM_NAME,
    arm_profile=ARM_PROFILE,
    geometry=YUMI_GEOMETRY,
    config=PRODUCTION_CONFIG,
    runtime_state=RUNTIME_STATE,
    output_path=OUT,
    yumi_urdf_path=YUMI_URDF_PATH,
    lula_descriptor_path=LULA_DESCRIPTOR_PATH,
    lula_tcp_urdf_path=LULA_TCP_URDF_PATH,
    workspace_x_m=tuple(WORKSPACE_X),
    workspace_y_m=tuple(WORKSPACE_Y),
    pickup_workspace_x_m=tuple(PICKUP_WORKSPACE_X),
    pickup_workspace_y_m=tuple(PICKUP_WORKSPACE_Y),
    validated_pickup_area=VALIDATED_PICKUP_AREA,
    placement_target_xy_m=tuple(PLACE_XY),
    planner_mode=PLANNER_MODE,
)).create()

TASK_SEQUENCE = SERVICES.task_sequence
SCENE = SERVICES.scene
GRASP_MONITOR = SERVICES.grasp_monitor
IK_PLANNER = SERVICES.ik_planner
CAMERA_MANAGER = SERVICES.camera_manager
PERCEPTION_FACTORY = SERVICES.perception_factory
RECOVERY_COORDINATOR = SERVICES.recovery_coordinator
OBSERVATION_POLICY = SERVICES.observation_policy
SUPERVISOR_POLICY = SERVICES.supervisor_policy
SAFETY_POLICY = SERVICES.safety_policy
COLLISION_PREFLIGHT_POLICY = SERVICES.collision_preflight_policy
DYNAMIC_LIMIT_POLICY = SERVICES.dynamic_limit_policy
PLAN_COMPOSER = SERVICES.plan_composer
LINK_COLLISION_CONTEXT = SERVICES.link_collision_context
TASK_VERIFIER = SERVICES.task_verifier
RESULT_REPORTER = SERVICES.result_reporter

ACTIVE_READY_POSE = list(ARM_PROFILE.ready_pose_deg)
ACTIVE_OBSERVATION_POSE = list(ARM_PROFILE.observation_pose_deg)
VALIDATED_ANCHOR_PICK_XY = list(ARM_PROFILE.validated_anchor_pick_xy_m)
PRODUCTION_INITIAL_CUBE_XY = None
INACTIVE_PARK_POSE = list(getattr(PRODUCTION_CONFIG.arms, "right" if IS_LEFT_ARM else "left").fixed_park_deg)

GRIPPER_OPEN = GRIPPER_CONFIG.open_m
MAX_ATTEMPTS = PLANNING_CONFIG.maximum_attempts
# Allow recovery attempts to approach from the preceding failed pose without
# exceeding joint dynamic limits. A far retry still reached 200.2 deg/s on
# joint 3 with 100 frames (180 deg/s limit); 130 frames provides useful margin
# while preserving the same preflight-checked path and endpoints.
APPROACH_FRAMES = ARM_PROFILE.approach_frames
# Use the established conservative contact descent. Exploration uses one
# upright attempt per point; a pose that cannot satisfy the unchanged dynamic
# and command-step guards is a red boundary instead of being forced through a
# slower retry or alternate wrist orientation.
DESCEND_FRAMES = ARM_PROFILE.descend_frames
SETTLE_OPEN_FRAMES = SEQUENCE_CONFIG.settle_open_frames
CLOSE_FRAMES = SEQUENCE_CONFIG.close_frames
LIFT_FRAMES = SEQUENCE_CONFIG.lift_frames
# Verify near the end of lift, and derive the absolute frame from all preceding
# phases.  A fixed value became premature when DESCEND_FRAMES was increased.
TRANSPORT_FRAMES = SEQUENCE_CONFIG.transport_frames

def gripper_command(opening_m):
    """Build a gripper command with the validated production drive gains.

    Args:
        opening_m: Requested symmetric finger opening in metres.

    Returns:
        A validated gripper command suitable for the Isaac drive controller.
    """
    return build_gripper_command(PRODUCTION_CONFIG, opening_m)

# Active names refer to the commanded arm; inactive names refer to the arm
# held at its validated fixed park pose.
ACTIVE_ARM_JOINTS = list(YUMI_GEOMETRY.active_joint_paths)
ACTIVE_ARM_URDF_JOINTS = list(YUMI_GEOMETRY.active_urdf_joint_names)
INACTIVE_ARM_URDF_JOINTS = list(YUMI_GEOMETRY.inactive_urdf_joint_names)
INACTIVE_ARM_JOINTS = list(YUMI_GEOMETRY.inactive_joint_paths)
GRIPPER_JOINTS = list(YUMI_GEOMETRY.gripper_joint_paths)

IK_FRAME = YUMI_GEOMETRY.ik_frame
MIN_VERTICAL_CLEARANCE_M = ARM_PROFILE.minimum_vertical_clearance_m
JOINT_LIMITS_DEG = [list(limits) for limits in YUMI_GEOMETRY.joint_limits_deg]

def in_workspace(xy):
    """Check whether an XY point lies inside broad planning bounds.

    Args:
        xy: World-frame planar position in metres.

    Returns:
        ``True`` when both coordinates are within configured planning limits.
    """
    return WORKSPACE_X[0] <= float(xy[0]) <= WORKSPACE_X[1] and WORKSPACE_Y[0] <= float(xy[1]) <= WORKSPACE_Y[1]


def in_pickup_workspace(xy):
    """Check whether XY matches a measured task-qualified pickup cell.

    Args:
        xy: World-frame planar pickup position in metres.

    Returns:
        ``True`` when the active arm qualified the point experimentally.
    """
    return is_qualified_spawn_xy_m(ARM_NAME, xy, tolerance_m=0.001)


def choose_initial_cube_xy():
    """Return the task-qualified cube location selected by the dispatcher.

    Returns:
        Mutable two-value XY position in metres.

    Raises:
        RuntimeError: If production was started without a dispatched point.
    """
    if PRODUCTION_INITIAL_CUBE_XY is None:
        raise RuntimeError("Automatic dispatcher did not provide an initial cube XY")
    return list(PRODUCTION_INITIAL_CUBE_XY)


def camera_pose_for_spawn(xy):
    """Compute the arm-calibrated overhead camera pose for a cube location.

    Args:
        xy: Expected world-frame cube position in metres.

    Returns:
        Camera position and cube-centred look-at point, both in metres.
    """
    relative = getattr(PRODUCTION_CONFIG.arms, ARM_NAME).camera_relative_position_m
    return (
        (
            float(xy[0]) + relative[0],
            float(xy[1]) + relative[1],
            relative[2],
        ),
        (float(xy[0]), float(xy[1]), GROUND_CUBE_Z),
    )


def phase_boundary_frames():
    """Return absolute attempt frames that border execution phases.

    Returns:
        Set of zero-based boundary-frame indices used for diagnostics.
    """
    return TASK_SEQUENCE.boundary_frames()


def total_task_frames():
    """Return the configured duration of one attempt in control frames."""
    return TASK_SEQUENCE.config.total_frames


def world_translation(stage, path):
    """Read a USD prim's world-frame translation through the grasp monitor.

    Args:
        stage: Active USD stage containing the requested prim.
        path: Absolute USD prim path.

    Returns:
        Three-dimensional world translation, or ``None`` when unavailable.
    """
    return GRASP_MONITOR.world_translation(stage, path)


LIFECYCLE = ControllerLifecycle(LifecycleConfig(
    arm_name=ARM_NAME,
    ready_output_path=READY_OUT,
    cube_path=CUBE_PATH,
    placement_marker_path=PLACE_MARKER_PATH,
    perception_marker_path=PERCEPTION_MARKER_PATH,
    placement_marker_half_size_m=PLACE_MARKER_HALF_SIZE_M,
    default_place_xy_m=tuple(DEFAULT_PLACE_XY),
    placement_xy_state=PLACE_XY,
    active_observation_pose_deg=tuple(ACTIVE_OBSERVATION_POSE),
    inactive_joint_paths=tuple(INACTIVE_ARM_JOINTS),
    inactive_park_pose_deg=tuple(INACTIVE_PARK_POSE),
    gripper_open_m=GRIPPER_OPEN,
    maximum_attempts=MAX_ATTEMPTS,
    validated_pickup_area=VALIDATED_PICKUP_AREA,
    cube_config=CUBE_CONFIG,
    observation_policy=OBSERVATION_POLICY,
    supervisor_policy=SUPERVISOR_POLICY,
    scene=SCENE,
    recovery=RECOVERY_COORDINATOR,
    grasp_monitor=GRASP_MONITOR,
    reporter=RESULT_REPORTER,
    camera_metadata={
        "prim_path": CAMERA_PATH,
        "resolution": CAMERA_RESOLUTION,
        "frequency_hz": CAMERA_FREQUENCY_HZ,
        "focal_length_mm": CAMERA_FOCAL_LENGTH_MM,
        "warmup_frames": CAMERA_WARMUP_FRAMES,
    },
    initial_cube_xy=choose_initial_cube_xy,
    gripper_command=gripper_command,
))

EXECUTION = ExecutionCoordinator(ExecutionConfig(
    camera_warmup_frames=CAMERA_WARMUP_FRAMES,
    maximum_camera_startup_frames=CAMERA_MAX_STARTUP_FRAMES,
    maximum_camera_refreshes=PRODUCTION_CONFIG.shared.camera.maximum_startup_refreshes,
    camera_refresh_frame=PRODUCTION_CONFIG.shared.camera.startup_refresh_frame,
    maximum_attempts=MAX_ATTEMPTS,
    gripper_open_m=GRIPPER_OPEN,
    recovery=RECOVERY_COORDINATOR,
    gripper_command=gripper_command,
    phase_boundary_frames=phase_boundary_frames,
    total_task_frames=total_task_frames,
))


def collision_preflight_joint_plan(poses):
    """Validate TCP clearance along named joint-space trajectory segments.

    Args:
        poses: Named start/end joint-pose segments in degrees.

    Returns:
        Collision-preflight report for the first violation or full path.
    """
    return collision_checks.validate_tcp_joint_plan(
        poses, IK_PLANNER.solver(), IK_FRAME, COLLISION_PREFLIGHT_POLICY
    )


def dynamic_preflight_joint_plan(recovery_pose, approach_pose, pick_pose, lift_pose, place_above_pose, place_pose):
    """Validate finite-difference dynamics for a complete task attempt.

    Args:
        recovery_pose: Attempt starting joint pose in degrees.
        approach_pose: Joint pose above the cube in degrees.
        pick_pose: Joint pose at grasp contact in degrees.
        lift_pose: Joint pose after lifting in degrees.
        place_above_pose: Joint pose above the placement target in degrees.
        place_pose: Joint pose at release height in degrees.

    Returns:
        Dynamic-limit report containing maxima and any first violation.
    """
    return collision_checks.validate_sequence_dynamics(
        TASK_SEQUENCE,
        (recovery_pose, approach_pose, pick_pose, lift_pose, place_above_pose, place_pose),
        DYNAMIC_LIMIT_POLICY,
    )


def link_collision_preflight_samples(segment_name, joint_poses, stage):
    """Validate full-link collision geometry for one sampled path segment.

    Args:
        segment_name: Diagnostic name of the trajectory segment.
        joint_poses: Ordered seven-joint samples in degrees.
        stage: Active USD stage used to resolve obstacles.

    Returns:
        Link-collision report for the segment.
    """
    return collision_checks.validate_link_samples(
        segment_name, joint_poses, stage, LINK_COLLISION_CONTEXT,
    )


def refresh_task_verifier_timing():
    """Synchronize verification checkpoints with current sequence timing.

    Side Effects:
        Replaces the task verifier policy using the installed phase lengths.
        This is required after cuMotion stretches phases to satisfy dynamics.
    """
    config = TASK_SEQUENCE.config
    TASK_VERIFIER.policy = build_verification_policy(
        VERIFICATION_CONFIG,
        VerificationTiming(
            approach_frames=config.approach_frames,
            descend_frames=config.descend_frames,
            settle_open_frames=config.settle_open_frames,
            close_frames=config.close_frames,
            lift_frames=config.lift_frames,
        ),
    )


def link_collision_preflight_joint_plan(poses, stage):
    """Validate full-link collision geometry across a complete joint plan.

    Args:
        poses: Named joint-space path segments in degrees.
        stage: Active USD stage containing robot and obstacle geometry.

    Returns:
        Aggregate report ending at the first unsafe segment.
    """
    return collision_checks.validate_link_joint_plan(
        poses, lambda name, samples: link_collision_preflight_samples(name, samples, stage)
    )


class ProductionPickPlaceController:
    """Coordinate one perception-driven, safety-checked pick/place cycle."""

    def __init__(self):
        """Initialize one run's Isaac services and mutable execution state.

        The constructor binds the current USD stage, creates run-scoped RGB-D
        perception, initializes safety supervision, and obtains the qualified
        cube position selected by the dispatcher.

        Raises:
            RuntimeError: If no dispatched cube position is available.
        """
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
        self.pick_pose = list(ACTIVE_READY_POSE)
        self.pick_rotation = [
            list(row) for row in ARM_PROFILE.pick_gripper_base_rotation
        ]
        self.pick_orientation_label = "upright"
        self.lift_pose = list(ACTIVE_READY_POSE)
        self.approach_pose = list(ACTIVE_READY_POSE)
        self.place_above_pose = list(ACTIVE_READY_POSE)
        self.place_pose = list(ACTIVE_READY_POSE)
        self.recovery_pose = list(ACTIVE_OBSERVATION_POSE)
        self.planner_mode = PLANNER_MODE
        self.planner_details = {}
        self.phase = "prepare"
        self.camera_warmup_frame = 0
        self.camera_errors = []
        self.planning_startup_errors = []
        self.planning_startup_failure_count = 0
        self.startup_camera_refreshes = 0
        RECOVERY_COORDINATOR.reset()
        self.lift_replanned_after_close = False
        self.safety_guard = CommandSafetyGuard(SAFETY_POLICY)
        self.cell_safety_interlock = CellSafetyInterlock()
        self.cell_safety_state = CellSafetyState()
        self.safety_events = []
        self.experiment_conditions = CUBE_CONFIG.model_dump()
        self.initial_cube_xy = choose_initial_cube_xy()
        self.run_id = getattr(
            self, "production_run_id", f"final-{int(time.time() * 1000)}"
        )
        self.perception_calibration = SCENE.world_to_robot_transform(self.stage)
        self.camera = self.create_rgbd_camera()
        self.perception = PERCEPTION_FACTORY.create(
            self.camera,
            self.perception_calibration,
            tuple(self.initial_cube_xy),
        )
        self.robot_controller = IsaacJointDriveController(self.stage, ACTIVE_ARM_JOINTS, GRIPPER_JOINTS)
        self.observations = []
        self.last_command_pose = list(ACTIVE_OBSERVATION_POSE)
        self.collision_preflight_reports = []
        self.dynamic_limit_reports = []
        self.link_collision_reports = []
        self.supervisor = TaskSupervisor(SUPERVISOR_POLICY)

    def create_rgbd_camera(self):
        """Acquire a shared RGB-D camera aimed at the selected cube location.

        Returns:
            Initialized Isaac RGB-D camera owned by the camera manager.
        """
        position, look_at = camera_pose_for_spawn(self.initial_cube_xy)
        camera = CAMERA_MANAGER.acquire(self.stage, position, look_at)
        self.camera_position = CAMERA_MANAGER.position
        self.camera_look_at = CAMERA_MANAGER.look_at
        return camera

    def _replace_rgbd_camera(self):
        """Replace a stale render product and rebuild run-scoped perception.

        Side Effects:
            Pauses and destroys the prior camera, clears shared camera state,
            and installs a new camera and calibrated perception adapter.
        """
        camera = RUNTIME_STATE.shared_camera
        if camera is not None:
            try:
                if hasattr(camera, "pause"):
                    camera.pause()
                camera.destroy()
            except Exception:
                pass
        RUNTIME_STATE.shared_camera = None
        RUNTIME_STATE.shared_camera_key = None
        RUNTIME_STATE.shared_camera_stage = None
        RUNTIME_STATE.shared_camera_pose = None
        self.camera = self.create_rgbd_camera()
        self.perception = PERCEPTION_FACTORY.create(
            self.camera,
            self.perception_calibration,
            tuple(self.initial_cube_xy),
            RESULT_DIR / f"{self.run_id}_rgbd_diagnostics.json",
        )

    def reset_scene_for_next_play(self, stop_timeline=False):
        """Reset scene, controller state, and optionally the Isaac timeline.

        Args:
            stop_timeline: Whether lifecycle reset should stop simulation play.
        """
        LIFECYCLE.reset(self, stop_timeline=stop_timeline)

    def plan_from_perception(self, update_state=False):
        """Observe the cube and install a fully validated pick/place plan.

        Args:
            update_state: Whether planning should first command the calibrated
                observation pose as the controller's current state.

        Raises:
            RuntimeError: If perception, IK, dynamics, or collision validation
                rejects the observation or generated plan.
        """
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
        anchor_error_m = vector_distance(perceived_xy, VALIDATED_ANCHOR_PICK_XY)
        IK_PLANNER.sync_base_pose(self.stage)
        try:
            plan = PLAN_COMPOSER.compose(
                observation.position_m,
                PLACE_XY,
                self.recovery_pose,
                anchor_error_m,
            )
        except Exception as exc:
            self.planner_mode = "planning_failed_closed"
            self.planner_details = {"failure_reason": repr(exc)}
            raise RuntimeError(f"Sequential Cartesian IK failed: {exc}") from exc
        self._apply_task_plan(plan)
        self._validate_task_plan()
        self._start_attempt(perceived_xy, update_state)

    def _apply_task_plan(self, plan):
        """Copy an immutable composed plan into mutable execution state.

        Args:
            plan: Validated Cartesian and joint-space task plan to install.
        """
        self.approach_pose = list(plan.approach_pose)
        self.pick_pose = list(plan.pick_pose)
        self.lift_pose = list(plan.lift_pose)
        self.place_above_pose = list(plan.place_above_pose)
        self.place_pose = list(plan.place_pose)
        self.descent_path = [list(row) for row in plan.descent_path]
        self.pick_rotation = [list(row) for row in plan.pick_rotation]
        self.pick_orientation_label = plan.orientation_label
        self.planner_mode = PLANNER_MODE
        self.planner_details = dict(plan.details)

    def _validate_task_plan(self):
        """Run TCP, dynamics, and full-link checks before robot motion.

        Raises:
            RuntimeError: If any safety preflight rejects the installed plan.
        """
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
        if not self.defer_dynamic_preflight():
            self.validate_current_sequence_dynamics()
        link_report = link_collision_preflight_joint_plan(planned_segments, self.stage)
        self.link_collision_reports.append(link_report.model_dump())
        if not link_report.allowed:
            raise RuntimeError(
                f"Full-link collision preflight rejected plan: {link_report.reason} "
                f"({link_report.link_a}, {link_report.link_b_or_obstacle})"
            )

    def defer_dynamic_preflight(self):
        """Indicate whether final path installation must precede dynamics checks.

        Returns:
            ``False`` for the base controller; cuMotion overrides this behavior.
        """
        return False

    def validate_current_sequence_dynamics(self, raise_on_failure=True):
        """Validate and record dynamics for the installed task sequence.

        Args:
            raise_on_failure: Whether an unsafe report should raise immediately.

        Returns:
            Dynamic-limit report for the sampled sequence.

        Raises:
            RuntimeError: If limits fail and ``raise_on_failure`` is true.
        """
        report = dynamic_preflight_joint_plan(
            self.last_command_pose,
            self.approach_pose,
            self.pick_pose,
            self.lift_pose,
            self.place_above_pose,
            self.place_pose,
        )
        self.dynamic_limit_reports.append(report.model_dump())
        if not report.allowed and raise_on_failure:
            raise RuntimeError(
                f"Dynamic-limit preflight rejected plan: {report.reason}"
            )
        return report

    def _start_attempt(self, perceived_xy, update_state=False):
        """Commit a validated plan and initialize per-attempt evidence.

        Args:
            perceived_xy: RGB-D cube position used by the installed plan.
            update_state: Whether to synchronize Isaac joint state at the
                calibrated observation pose before starting.
        """
        if update_state:
            self.recovery_pose = list(ACTIVE_OBSERVATION_POSE)
            self.robot_controller.command_arm(
                JointPositionCommand(positions_deg=tuple(ACTIVE_OBSERVATION_POSE)),
                update_state=True,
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
        """Reset the scene, register Isaac callbacks, and publish readiness."""
        LIFECYCLE.prepare(self)

    def on_timeline_event(self, event):
        """Handle an Isaac timeline event through the lifecycle service.

        Args:
            event: Timeline event emitted by Isaac Sim.
        """
        LIFECYCLE.on_timeline_event(self, event)

    def sample(self, reason):
        """Record synchronized cube, finger, and placement diagnostics.

        Args:
            reason: Human-readable checkpoint or event associated with sample.
        """
        cube = world_translation(self.stage, CUBE_PATH)
        ref = GRASP_MONITOR.finger_reference(self.stage)
        pad = ref[0] if ref else None
        metrics = GRASP_MONITOR.metrics(self.stage)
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
            "place_xy_error_m": GRASP_MONITOR.placement_error_m(self.stage, PLACE_XY),
        }
        self.samples.append(payload)
        if self.attempts:
            self.attempts[-1].setdefault("samples", []).append(payload)

    def replan_lift_from_post_close_cube(self):
        """Recompute lift IK from the cube's measured post-close position.

        The operation runs at most once per attempt. A failed replan is logged
        and leaves the original validated lift pose intact.
        """
        if self.lift_replanned_after_close:
            return
        self.lift_replanned_after_close = True
        cube = world_translation(self.stage, CUBE_PATH)
        if cube is None:
            return
        actual_xy = [float(cube[0]), float(cube[1])]
        lift_target = [actual_xy[0], actual_xy[1], float(cube[2]) + MIN_VERTICAL_CLEARANCE_M]
        try:
            lift = IK_PLANNER.solve(lift_target, self.pick_rotation, self.pick_pose, "post_close_lift")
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
        """Compute arm and gripper targets for the current attempt frame.

        Returns:
            Joint target list in degrees and symmetric gripper opening in metres.
        """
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
        """Return whether current physical state requires recovery.

        Returns:
            Retry flag and optional reason code.
        """
        return TASK_VERIFIER.should_retry(
            self.stage, self.phase, self.attempt_frame, PLACE_XY
        )

    def begin_recovery_perception(self):
        """Retarget recovery RGB-D perception to the latest cube position.

        The current USD cube pose is preferred; the last perceived or initial
        position is used only when the cube prim cannot be resolved.
        """
        cube = world_translation(self.stage, CUBE_PATH)
        recovery_xy = (
            [float(cube[0]), float(cube[1])]
            if cube is not None
            else list(self.current_perceived_xy or self.initial_cube_xy)
        )
        RECOVERY_COORDINATOR.begin(
            self.camera, self.perception, recovery_xy, camera_pose_for_spawn
        )
        self.camera_position = CAMERA_MANAGER.position
        self.camera_look_at = CAMERA_MANAGER.look_at

    def try_recovery_perception(self):
        """Poll recovery until fresh RGB-D produces a valid plan.

        Returns:
            ``True`` when recovery planning completes.
        """
        return RECOVERY_COORDINATOR.poll(
            lambda: self.plan_from_perception(update_state=False)
        )

    def on_update(self, _event):
        """Advance the production controller by one Isaac application update.

        Args:
            _event: Kit update event; its payload is not required.
        """
        EXECUTION.on_update(self)

    def finish(self, passed, reason=None):
        """Finalize supervision, evidence reporting, and return-to-park state.

        Args:
            passed: Whether full-task verification succeeded.
            reason: Optional terminal failure or diagnostic reason.
        """
        LIFECYCLE.finish(self, passed, reason)

def activate_controller():
    """Replace any stale controller with the selected production arm.

    Returns:
        Newly activated production controller instance.
    """
    return activate_selected_controller(RUNTIME_STATE, ARM_NAME)


if __name__ == "__main__":
    activate_controller()
