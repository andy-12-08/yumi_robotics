"""Reusable control-cycle result assembly and persistence."""

from pathlib import Path
from typing import Any

from pydantic import BaseModel, ConfigDict, Field

from atomic_json import write_json_atomic


class ReportConfig(BaseModel):
    """Immutable metadata and policies included in task reports."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    output_path: Path
    arm_name: str = Field(min_length=1)
    max_attempts: int = Field(gt=0)
    place_xy: list[float]
    place_tolerance_m: float = Field(gt=0.0)
    target_id: str = Field(default="placement_target", min_length=1)
    workspace_x: list[float]
    workspace_y: list[float]
    pickup_workspace_x: list[float]
    pickup_workspace_y: list[float]
    validated_pickup_area: dict[str, Any]
    camera_path: str
    camera_resolution: tuple[int, int]
    camera_frequency_hz: float
    camera_focal_length_mm: float
    camera_warmup_frames: int
    observation_policy: Any
    safety_policy: Any
    collision_policy: Any
    link_collision_policy: Any
    dynamic_policy: Any
    supervisor_policy: Any
    task_sequence: Any


class ResultReporter:
    """Build and persist structured control-cycle evidence."""

    def __init__(self, config: ReportConfig) -> None:
        """Initialize structured result assembly and persistence.

        Args:
            config: Validated report metadata and policies.
        """
        self.config = config

    def build(
        self,
        controller: Any,
        passed: bool,
        reason: str | None,
        final_object: Any,
        final_object_to_gripper_m: float | None,
        final_place_error_m: float | None,
    ) -> dict[str, Any]:
        """Build a serializable cycle report.

        Args:
            controller: Completed pick-and-place controller.
            passed: Whether the task passed verification.
            reason: Optional failure reason.
            final_object: Final object world translation.
            final_object_to_gripper_m: Final object-to-gripper distance.
            final_place_error_m: Final planar placement error.

        Returns:
            JSON-compatible report dictionary.
        """
        c = self.config
        return {
            "stage": "Autonomous pick-place with perception, planning, and recovery",
            "passed": bool(passed), "failure_reason": reason,
            "run_id": controller.run_id, "frames": controller.frame,
            "attempts_used": controller.attempt, "max_attempts": c.max_attempts,
            "initial_object_xy_m": controller.initial_cube_xy,
            "placement_target_id": c.target_id,
            "place_xy": c.place_xy, "place_xy_tolerance_m": c.place_tolerance_m,
            "workspace_x": c.workspace_x, "workspace_y": c.workspace_y,
            "pickup_workspace_x": c.pickup_workspace_x,
            "pickup_workspace_y": c.pickup_workspace_y,
            "validated_pickup_area": c.validated_pickup_area,
            "experiment_conditions": dict(controller.experiment_conditions),
            "perception": controller.experiment_conditions.get(
                "perception_label", "unspecified_object_perception"
            ),
            "camera": {
                "prim_path": c.camera_path, "resolution": c.camera_resolution,
                "frequency_hz": c.camera_frequency_hz,
                "focal_length_mm": c.camera_focal_length_mm,
                "warmup_frames": c.camera_warmup_frames,
                "startup_update_frames": controller.camera_warmup_frame,
                "position_world_m": controller.camera_position,
                "look_at_world_m": controller.camera_look_at,
                "startup_errors": controller.camera_errors,
            },
            "planning_startup_errors": controller.planning_startup_errors,
            "perception_calibration": {
                **controller.perception_calibration.model_dump(),
                "method": "live_usd_robot_base_frame_measurement",
            },
            "observation_policy": c.observation_policy.model_dump(),
            "observations": controller.observations,
            "planner": controller.planner_mode,
            "planner_details": controller.planner_details,
            "closed_loop_recovery": True, "carry_assist": False,
            "physical_grasp_required": True,
            "application_safety_policy": {
                "joint_limits_deg": c.safety_policy.joint_limits_deg,
                "gripper_limits_m": c.safety_policy.gripper_limits_m,
                "max_joint_step_deg": c.safety_policy.max_joint_step_deg,
                "max_gripper_step_m": c.safety_policy.max_gripper_step_m,
                "safety_rated": False,
            },
            "cell_safety_state": controller.cell_safety_state.model_dump(),
            "cell_safety_layer": "simulation_only_not_safety_rated",
            "safety_events": controller.safety_events,
            "robot_controller_adapter": type(controller.robot_controller).__name__,
            "robot_command_count": controller.robot_controller.command_count,
            "collision_preflight_policy": c.collision_policy.model_dump(),
            "collision_preflight_reports": controller.collision_preflight_reports,
            "link_collision_policy": c.link_collision_policy.model_dump(),
            "link_collision_reports": controller.link_collision_reports,
            "dynamic_limit_policy": c.dynamic_policy.model_dump(),
            "dynamic_limit_reports": controller.dynamic_limit_reports,
            "supervisor_policy": c.supervisor_policy.model_dump(),
            "supervisor": controller.supervisor.snapshot(controller.frame, controller.attempt).model_dump(mode="json"),
            "trajectory_profile": "sampled_quintic_minimum_jerk",
            "trajectory_control_period_s": c.task_sequence.config.control_period_s,
            "trajectory_phase_durations_s": c.task_sequence.config.phase_durations_s,
            "start_pose": f"{c.arm_name}_arm_ready_pose_then_perceived_cube_approach",
            "final_object_center_m": (
                [float(final_object[i]) for i in range(3)]
                if final_object else None
            ),
            "final_object_to_gripper_m": final_object_to_gripper_m,
            "final_place_xy_error_m": final_place_error_m,
            "attempts": controller.attempts, "samples": controller.samples,
        }

    def write(self, result: dict[str, Any]) -> None:
        """Persist a complete control report using atomic replacement.

        Args:
            result: JSON-compatible result dictionary.
        """
        write_json_atomic(self.config.output_path, result)
