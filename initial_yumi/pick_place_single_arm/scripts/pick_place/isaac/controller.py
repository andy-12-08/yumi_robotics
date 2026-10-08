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
from pick_place.isaac.attempt_coordinator import (
    AttemptCoordinatorConfig,
    PickPlaceAttemptCoordinator,
)
from pick_place.isaac.controller_factory import gripper_command as build_gripper_command
from pick_place.isaac.controller_context import build_controller_context
from pick_place.isaac.trajectory_preflight import (
    AttemptJointPlan,
    TrajectoryPreflightService,
)
from pick_place.isaac.activation import activate_selected_controller
from pick_place.isaac.lifecycle import ControllerLifecycle, LifecycleConfig
from pick_place.isaac.execution import ExecutionConfig, ExecutionCoordinator
from pick_place.workspace import is_qualified_spawn_xy_m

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
from pick_place.core.supervisor import TaskSupervisor
from pick_place.isaac.camera_defaults import (
    CAMERA_PATH, CAMERA_RESOLUTION, CAMERA_FREQUENCY_HZ,
    CAMERA_FOCAL_LENGTH_MM, CAMERA_WARMUP_FRAMES, CAMERA_MAX_STARTUP_FRAMES,
)

import carb
import omni.timeline
import omni.usd


CONTEXT = build_controller_context(__file__)
RUNTIME_STATE = CONTEXT.runtime_state
ARM_NAME = CONTEXT.arm_name
ROBOT_DEFINITION = CONTEXT.robot_definition
INACTIVE_ROBOT_DEFINITION = CONTEXT.inactive_robot_definition
ARM_PROFILE = ROBOT_DEFINITION.profile
YUMI_GEOMETRY = ROBOT_DEFINITION.geometry
ACTIVE_SUFFIX = YUMI_GEOMETRY.active_suffix
CONTROLLER_API_VERSION = 33
RUNTIME_DIR = CONTEXT.runtime_dir
RESULT_DIR = CONTEXT.result_dir
OUT = CONTEXT.output_path
READY_OUT = CONTEXT.ready_output_path
PICK_PLACE_CONFIG = CONTEXT.configuration
OBJECT_PROFILE = CONTEXT.object_profile
TARGET_PROFILE = CONTEXT.target_profile
GRIPPER_CONFIG = PICK_PLACE_CONFIG.shared.gripper
SEQUENCE_CONFIG = PICK_PLACE_CONFIG.shared.task_sequence
VERIFICATION_CONFIG = PICK_PLACE_CONFIG.shared.verification
PLANNING_CONFIG = PICK_PLACE_CONFIG.shared.planning

CUBE_PATH = "/World/Hold_Test_Cube_35mm"
PLACE_MARKER_PATH = "/World/Final_Place_Target"
PERCEPTION_MARKER_PATH = "/World/Final_Perceived_Cube_Target"


CUBE_SIZE = OBJECT_PROFILE.dimensions_m[0]
GROUND_CUBE_Z = CUBE_SIZE * 0.5

# One physically validated destination shared by both arms.
DEFAULT_PLACE_XY = list(TARGET_PROFILE.pose.position_m[:2])
PLACE_MARKER_HALF_SIZE_M = TARGET_PROFILE.marker_half_size_m
# Runtime task goal. An existing /World/Final_Place_Target overrides the
# fallback, allowing the destination to be authored or moved in the USD scene.
PLACE_XY = list(DEFAULT_PLACE_XY)
PICKUP_WORKSPACE_X = list(CONTEXT.pickup_workspace_x_m)
PICKUP_WORKSPACE_Y = list(CONTEXT.pickup_workspace_y_m)
# Joint-space motion between qualified endpoints can make the TCP bow slightly
# beyond their XY envelope. This guard is not a pickup qualification boundary;
# retain enough transit margin to avoid rejecting measured workspace points.
WORKSPACE_X = list(CONTEXT.workspace_x_m)
WORKSPACE_Y = list(CONTEXT.workspace_y_m)
VALIDATED_PICKUP_AREA = CONTEXT.validated_pickup_area
PLANNER_MODE = CONTEXT.planner_mode
SERVICES = CONTEXT.services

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
INITIAL_OBJECT_XY = None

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
    """Build a gripper command with the validated drive gains.

    Args:
        opening_m: Requested symmetric finger opening in metres.

    Returns:
        A validated gripper command suitable for the Isaac drive controller.
    """
    return build_gripper_command(PICK_PLACE_CONFIG, opening_m)

# Active names refer to the commanded arm; inactive names refer to the arm
# held at its validated fixed park pose.
ACTIVE_ARM_URDF_JOINTS = list(YUMI_GEOMETRY.active_urdf_joint_names)
INACTIVE_ARM_URDF_JOINTS = list(YUMI_GEOMETRY.inactive_urdf_joint_names)

IK_FRAME = YUMI_GEOMETRY.ik_frame
MIN_VERTICAL_CLEARANCE_M = ARM_PROFILE.minimum_vertical_clearance_m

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
        RuntimeError: If control was started without a dispatched point.
    """
    if INITIAL_OBJECT_XY is None:
        raise RuntimeError("Automatic dispatcher did not provide an initial cube XY")
    return list(INITIAL_OBJECT_XY)


def camera_pose_for_spawn(xy):
    """Compute the arm-calibrated overhead camera pose for a cube location.

    Args:
        xy: Expected world-frame cube position in metres.

    Returns:
        Camera position and cube-centred look-at point, both in metres.
    """
    relative = getattr(PICK_PLACE_CONFIG.arms, ARM_NAME).camera_relative_position_m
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
    placement_marker_color_rgb=TARGET_PROFILE.marker_color_rgb,
    default_place_xy_m=tuple(DEFAULT_PLACE_XY),
    placement_xy_state=PLACE_XY,
    active_observation_pose_deg=tuple(ACTIVE_OBSERVATION_POSE),
    gripper_open_m=GRIPPER_OPEN,
    maximum_attempts=MAX_ATTEMPTS,
    validated_pickup_area=VALIDATED_PICKUP_AREA,
    cube_config=OBJECT_PROFILE,
    target_profile=TARGET_PROFILE,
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
    maximum_camera_refreshes=PICK_PLACE_CONFIG.shared.camera.maximum_startup_refreshes,
    camera_refresh_frame=PICK_PLACE_CONFIG.shared.camera.startup_refresh_frame,
    maximum_attempts=MAX_ATTEMPTS,
    gripper_open_m=GRIPPER_OPEN,
    recovery=RECOVERY_COORDINATOR,
    gripper_command=gripper_command,
    phase_boundary_frames=phase_boundary_frames,
    total_task_frames=total_task_frames,
))
PREFLIGHT = TrajectoryPreflightService(
    SERVICES,
    VERIFICATION_CONFIG,
    TARGET_PROFILE.position_tolerance_m,
)
ATTEMPT_COORDINATOR = PickPlaceAttemptCoordinator(AttemptCoordinatorConfig(
    object_id=OBJECT_PROFILE.object_id,
    object_prim_path=CUBE_PATH,
    observation_policy=OBSERVATION_POLICY,
    anchor_pick_xy_m=tuple(VALIDATED_ANCHOR_PICK_XY),
    observation_pose_deg=tuple(ACTIVE_OBSERVATION_POSE),
    placement_xy=lambda: list(PLACE_XY),
    planner_mode=PLANNER_MODE,
    ik_planner=IK_PLANNER,
    plan_composer=PLAN_COMPOSER,
    preflight=PREFLIGHT,
    in_workspace=in_workspace,
    in_pickup_workspace=in_pickup_workspace,
))


class PickPlaceController:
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
        self.experiment_conditions = OBJECT_PROFILE.model_dump(mode="json")
        self.initial_cube_xy = choose_initial_cube_xy()
        self.run_id = getattr(self, "run_id", f"control-{int(time.time() * 1000)}")
        self.perception_calibration = SCENE.world_to_robot_transform(self.stage)
        self.camera = self.create_rgbd_camera()
        self.perception = PERCEPTION_FACTORY.create(
            self.camera,
            self.perception_calibration,
            tuple(self.initial_cube_xy),
        )
        self.robot_controller = ROBOT_DEFINITION.create_adapter(self.stage)
        self.inactive_robot_controller = INACTIVE_ROBOT_DEFINITION.create_adapter(
            self.stage
        )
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
        ATTEMPT_COORDINATOR.plan(self, update_state)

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
        report = PREFLIGHT.validate_dynamics(AttemptJointPlan(
            recovery_pose=tuple(self.last_command_pose),
            approach_pose=tuple(self.approach_pose),
            pick_pose=tuple(self.pick_pose),
            lift_pose=tuple(self.lift_pose),
            place_above_pose=tuple(self.place_above_pose),
            place_pose=tuple(self.place_pose),
        ))
        self.dynamic_limit_reports.append(report.model_dump())
        if not report.allowed and raise_on_failure:
            raise RuntimeError(
                f"Dynamic-limit preflight rejected plan: {report.reason}"
            )
        return report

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
        """Advance the pick-and-place controller by one Isaac application update.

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
    """Replace any stale controller with the selected active arm.

    Returns:
        Newly activated pick-and-place controller instance.
    """
    return activate_selected_controller(RUNTIME_STATE, ARM_NAME)


if __name__ == "__main__":
    activate_controller()
