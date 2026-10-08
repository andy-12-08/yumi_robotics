"""Isaac scene reset, readiness, timeline, and result lifecycle."""

import json
import time
from pathlib import Path
from typing import Any, Callable

import carb
import omni.kit.app
import omni.physx
import omni.timeline
from pydantic import BaseModel, ConfigDict

from pick_place.core.control import JointPositionCommand, RobotCommand
from pick_place.core.supervisor import SupervisorMode
from atomic_json import write_json_atomic


class LifecycleConfig(BaseModel):
    """Provide immutable metadata and services required by run lifecycle."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    arm_name: str
    ready_output_path: Path
    cube_path: str
    placement_marker_path: str
    perception_marker_path: str
    placement_marker_half_size_m: float
    placement_marker_color_rgb: tuple[float, float, float]
    default_place_xy_m: tuple[float, float]
    placement_xy_state: list[float]
    active_observation_pose_deg: tuple[float, ...]
    gripper_open_m: float
    maximum_attempts: int
    validated_pickup_area: dict[str, Any]
    cube_config: Any
    target_profile: Any
    observation_policy: Any
    supervisor_policy: Any
    scene: Any
    recovery: Any
    grasp_monitor: Any
    reporter: Any
    camera_metadata: dict[str, Any]
    initial_cube_xy: Callable[[], list[float]]
    gripper_command: Callable[[float], Any]


class ControllerLifecycle:
    """Coordinate scene and reporting boundaries around task execution."""

    def __init__(self, config: LifecycleConfig) -> None:
        """Store validated lifecycle dependencies.

        Args:
            config: Scene, policy, reporting, and arm-specific dependencies.
        """
        self.config = config

    def reset(self, controller: Any, stop_timeline: bool = False) -> None:
        """Restore scene objects and controller state for another UI run.

        Args:
            controller: Controller whose mutable execution state is reset.
            stop_timeline: Stop Isaac before rebuilding physical objects.
        """
        c = self.config
        if stop_timeline:
            controller.timeline.stop()
        try:
            omni.physx.get_physx_interface().reset_simulation()
        except Exception:
            pass
        controller.frame = 0
        controller.attempt_frame = 0
        controller.attempt = 0
        controller.done = False
        controller.started = False
        controller.samples = []
        controller.attempts = []
        controller.phase = "prepare"
        controller.camera_warmup_frame = 0
        controller.camera_errors = []
        controller.planning_startup_errors = []
        controller.planning_startup_failure_count = 0
        controller.startup_camera_refreshes = 0
        c.recovery.reset()
        controller.lift_replanned_after_close = False
        controller.safety_events = []
        controller.observations = []
        controller.last_command_pose = list(c.active_observation_pose_deg)
        controller.recovery_pose = list(c.active_observation_pose_deg)
        controller.collision_preflight_reports = []
        controller.dynamic_limit_reports = []
        controller.link_collision_reports = []
        controller.supervisor.reset()
        controller.initial_cube_xy = c.initial_cube_xy()
        controller.run_id = getattr(
            controller, "run_id", f"control-{int(time.time() * 1000)}"
        )
        controller.experiment_conditions = c.cube_config.model_dump()
        material = c.scene.setup_physics(controller.stage)
        c.scene.create_rigid_object(
            controller.stage, material, controller.initial_cube_xy, kinematic=False
        )
        controller._replace_rgbd_camera()
        c.scene.create_square_marker(
            controller.stage,
            c.placement_marker_path,
            c.default_place_xy_m,
            c.placement_marker_color_rgb,
            half_size_m=c.placement_marker_half_size_m,
        )
        c.placement_xy_state[:] = c.scene.marker_xy(
            controller.stage, c.placement_marker_path, c.default_place_xy_m
        )
        if controller.stage.GetPrimAtPath(c.perception_marker_path):
            controller.stage.RemovePrim(c.perception_marker_path)
        controller.inactive_robot_controller.set_park_pose(update_state=True)
        controller.robot_controller.apply(RobotCommand(
            arm=JointPositionCommand(positions_deg=c.active_observation_pose_deg),
            gripper=c.gripper_command(c.gripper_open_m),
        ), update_state=True)
        controller.safety_guard.reset(
            c.active_observation_pose_deg, c.gripper_open_m
        )
        controller.robot_controller.command_gripper(
            c.gripper_command(c.gripper_open_m), update_state=True
        )
        controller.ready_for_play = True
        controller.supervisor.ready()

    def prepare(self, controller: Any) -> None:
        """Prepare a controller and scene for a new interactive control run.

        Args:
            controller: Pick-and-place controller whose state and callbacks are initialized.

        Side Effects:
            Resets the scene, configures drives, subscribes lifecycle callbacks,
            starts playback, and publishes ready metadata.
        """
        c = self.config
        if not controller.stage or not controller.stage.GetPrimAtPath("/yumi"):
            raise RuntimeError("Missing /yumi. Open the YuMi stage first.")
        self.reset(controller)
        stream = omni.kit.app.get_app().get_update_event_stream()
        controller.subscription = stream.create_subscription_to_pop(
            controller.on_update, name="yumi_final_autonomous_pick_place"
        )
        timeline_events = controller.timeline.get_timeline_event_stream()
        controller.timeline_subscription = timeline_events.create_subscription_to_pop(
            controller.on_timeline_event,
            name="yumi_final_autonomous_pick_place_timeline",
        )
        payload = {
            "ready": True,
            "message": "Press Play in Isaac UI; RGB-D will warm up before autonomous pick-place.",
            "run_id": controller.run_id,
            "initial_cube_xy": controller.initial_cube_xy,
            "validated_pickup_area": c.validated_pickup_area,
            "experiment_conditions": controller.experiment_conditions,
            "placement_target": c.target_profile.model_dump(mode="json"),
            "place_xy": c.placement_xy_state,
            "max_attempts": c.maximum_attempts,
            "perception": controller.experiment_conditions["perception_label"],
            "camera": {
                **c.camera_metadata,
                "position_world_m": controller.camera_position,
                "look_at_world_m": controller.camera_look_at,
            },
            "perception_calibration": {
                **controller.perception_calibration.model_dump(),
                "method": "live_usd_robot_base_frame_measurement",
            },
            "observation_policy": c.observation_policy.model_dump(),
            "planner": controller.planner_mode,
            "planner_details": controller.planner_details,
            "closed_loop_recovery": True,
            "carry_assist": False,
            "start_pose": f"{c.arm_name}_arm_observation_pose_then_perceived_cube_approach",
            "supervisor_policy": c.supervisor_policy.model_dump(),
        }
        write_json_atomic(c.ready_output_path, payload)
        carb.log_info(json.dumps(payload))

    def on_timeline_event(self, controller: Any, event: Any) -> None:
        """Reset a controller when the Isaac timeline stops."""
        if event.type != int(omni.timeline.TimelineEventType.STOP):
            return
        controller.was_playing = False
        self.reset(controller)

    def finish(
        self,
        controller: Any,
        passed: bool,
        reason: str | None = None,
    ) -> None:
        """Finalize supervision and persist structured task evidence.

        Args:
            controller: Controller completing execution.
            passed: Whether full task verification succeeded.
            reason: Optional stable failure reason.

        Side Effects:
            Sets terminal controller/supervisor state, measures final geometry,
            and writes the structured control result.
        """
        c = self.config
        controller.control_task_passed = bool(passed)
        controller.control_task_reason = reason
        controller.done = True
        if passed:
            controller.supervisor.succeed()
        elif controller.supervisor.mode != SupervisorMode.FAULTED:
            controller.supervisor.fault(
                code=str(reason or "task_failed"),
                message=str(reason or "Task verification failed"),
                frame=controller.frame,
                attempt=controller.attempt,
            )
        final_object = c.grasp_monitor.world_translation(
            controller.stage, c.cube_path
        )
        final_object_to_gripper = c.grasp_monitor.cube_to_pad_distance_m(
            controller.stage
        )
        final_error = c.grasp_monitor.placement_error_m(
            controller.stage, c.placement_xy_state
        )
        result = c.reporter.build(
            controller,
            passed,
            reason,
            final_object,
            final_object_to_gripper,
            final_error,
        )
        c.reporter.write(result)
        carb.log_info(f"Final autonomous pick-place finished: {json.dumps(result)}")
