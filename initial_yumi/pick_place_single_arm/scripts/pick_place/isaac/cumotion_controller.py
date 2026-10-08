"""cuMotion specialization of the shared pick-and-place controller."""

import json
import math

import carb

from pick_place.core.task_sequence import minimum_jerk
from atomic_json import write_json_atomic
from pick_place.kinematics import lerp_pose
from pick_place.isaac.controller import (
    CONTEXT,
    PREFLIGHT,
    PickPlaceController,
)
from pick_place.isaac.cumotion import CumotionConfig, CumotionPlanner
from pick_place.isaac.service_adapters import CumotionPlannerAdapter
from manipulation.models import MotionPlanRequest


ARM_NAME = CONTEXT.arm_name
GEOMETRY = CONTEXT.robot_definition.geometry
PROFILE = CONTEXT.robot_definition.profile
SERVICES = CONTEXT.services
TASK_SEQUENCE = SERVICES.task_sequence
DYNAMIC_LIMIT_POLICY = SERVICES.dynamic_limit_policy
IK_PLANNER = SERVICES.ik_planner
RUNTIME_STATE = CONTEXT.runtime_state
RUNTIME_DIR = CONTEXT.runtime_dir
OUT = CONTEXT.output_path
PLANNER_MODE = CONTEXT.planner_mode
ACTIVE_SUFFIX = GEOMETRY.active_suffix
IK_FRAME = GEOMETRY.ik_frame
ACTIVE_ARM_URDF_JOINTS = GEOMETRY.active_urdf_joint_names
INACTIVE_ARM_URDF_JOINTS = GEOMETRY.inactive_urdf_joint_names
ACTIVE_READY_POSE = PROFILE.ready_pose_deg
APPROACH_FRAMES = PROFILE.approach_frames
TRANSPORT_FRAMES = CONTEXT.configuration.shared.task_sequence.transport_frames


CUMOTION_DIR = RUNTIME_DIR / f"cumotion_yumi_{ARM_NAME}_arm"
CUMOTION_PLANNER = CumotionPlanner(
    CumotionConfig(
        arm_name=ARM_NAME,
        active_suffix=ACTIVE_SUFFIX,
        asset_directory=CUMOTION_DIR,
        tcp_frame=IK_FRAME,
        active_joint_names=tuple(ACTIVE_ARM_URDF_JOINTS),
        inactive_joint_names=tuple(INACTIVE_ARM_URDF_JOINTS),
        ready_pose_deg=tuple(ACTIVE_READY_POSE),
        maximum_velocity_rad_s=0.55,
        maximum_acceleration_rad_s2=1.2,
        cache_version="control-v3",
    ),
    IK_PLANNER,
    RUNTIME_STATE,
)

_BASE_MOTION_FRAMES = {
    name: int(getattr(TASK_SEQUENCE.config, name))
    for name in (
        "approach_frames", "descend_frames", "lift_frames",
        "transport_frames", "lower_frames", "retreat_frames",
    )
}


def _required_time_scale(report) -> float:
    """Compute the uniform duration multiplier required by dynamic limits.

    Args:
        report: Joint-dynamics validation report containing observed extrema and
            configured velocity, acceleration, and jerk limits.

    Returns:
        Scale factor of at least one; acceleration and jerk ratios are converted
        using square and cube roots because they scale with time powers.
    """
    velocity = max(
        observed / limit for observed, limit in zip(
            report.maximum_velocity_deg_s,
            DYNAMIC_LIMIT_POLICY.maximum_velocity_deg_s,
        )
    )
    acceleration = math.sqrt(max(
        observed / limit for observed, limit in zip(
            report.maximum_acceleration_deg_s2,
            DYNAMIC_LIMIT_POLICY.maximum_acceleration_deg_s2,
        )
    ))
    jerk = max(
        observed / limit for observed, limit in zip(
            report.maximum_jerk_deg_s3,
            DYNAMIC_LIMIT_POLICY.maximum_jerk_deg_s3,
        )
    ) ** (1.0 / 3.0)
    return max(1.0, velocity, acceleration, jerk)


class CumotionPickPlaceController(PickPlaceController):
    """Run the shared task controller with cuMotion free-space paths."""

    def __init__(self) -> None:
        """Initialize shared task and cuMotion state."""
        CUMOTION_PLANNER.planner = None
        CUMOTION_PLANNER.diagnostics = {"initialized": False, "planned_segments": []}
        self.cumotion_diagnostics = CUMOTION_PLANNER.diagnostics
        super().__init__()
        self.planner_mode = PLANNER_MODE

    def ensure_cumotion(self) -> None:
        """Initialize cuMotion resources for the active USD stage."""
        CUMOTION_PLANNER.ensure(self.stage)

    def defer_dynamic_preflight(self):
        """Defer dynamics until the final cuMotion approach path is installed."""
        return True

    def _reset_motion_timing(self) -> None:
        """Restore validated baseline phase lengths before planning a new run."""
        for name, frames in _BASE_MOTION_FRAMES.items():
            setattr(TASK_SEQUENCE.config, name, frames)
        PREFLIGHT.refresh_verifier_timing()

    def _time_scale_sequence_to_limits(self) -> None:
        """Lengthen free-space phases until sequence dynamics satisfy limits.

        Side Effects:
            Mutates phase frame counts and stores the most recent dynamic report.

        Raises:
            RuntimeError: If four rescaling passes cannot satisfy the limits.
        """
        for _ in range(4):
            report = super().validate_current_sequence_dynamics(
                raise_on_failure=False
            )
            if report.allowed:
                PREFLIGHT.refresh_verifier_timing()
                return
            scale = _required_time_scale(report) * 1.05
            if scale > 3.0:
                raise RuntimeError(
                    f"Dynamic-limit trajectory requires excessive time scaling: {scale:.3f}"
                )
            for name, baseline in _BASE_MOTION_FRAMES.items():
                setattr(TASK_SEQUENCE.config, name, max(
                    getattr(TASK_SEQUENCE.config, name),
                    int(math.ceil(baseline * scale)),
                ))
        super().validate_current_sequence_dynamics()

    def plan_cumotion_segment(self, name, start_deg, goal_deg):
        """Plan one cuMotion segment and reject unsafe sampled link geometry.

        Args:
            name: Segment identifier used in diagnostics.
            start_deg: Initial arm joint pose in degrees.
            goal_deg: Desired arm joint pose in degrees.

        Returns:
            Sampled, collision-validated joint path in degrees.
        """

        def validate(segment, rows):
            """Validate and record one generated cuMotion path."""
            report = PREFLIGHT.validate_link_samples(segment, rows, self.stage)
            self.link_collision_reports.append(report.model_dump())
            return report

        adapter = CumotionPlannerAdapter(
            CUMOTION_PLANNER,
            self.stage,
            TASK_SEQUENCE.config.control_period_s,
            validate,
        )
        plan = adapter.plan(MotionPlanRequest(
            arm_id=ARM_NAME,
            start_positions_rad=tuple(math.radians(value) for value in start_deg),
            goal_positions_rad=tuple(math.radians(value) for value in goal_deg),
            segment_name=name,
        ))
        return [
            [math.degrees(value) for value in waypoint]
            for waypoint in plan.waypoints_rad
        ]

    def plan_from_perception(self, update_state: bool = False) -> None:
        """Build task poses and validated free-space paths from perception.

        Args:
            update_state: Whether to publish the resulting plan into controller
                execution state immediately.

        Side Effects:
            Replaces planned task poses, cuMotion paths, and dynamic-preflight
            diagnostics for the current attempt.
        """
        self.ensure_cumotion()
        self._reset_motion_timing()
        TASK_SEQUENCE.free_space.clear()
        TASK_SEQUENCE.config.transport_frames = TRANSPORT_FRAMES
        super().plan_from_perception(update_state=update_state)
        self.planner_mode = PLANNER_MODE
        try:
            approach_samples = self.plan_cumotion_segment(
                "recovery_to_approach", self.recovery_pose, self.approach_pose,
            )
        except Exception as exc:
            approach_samples = [
                lerp_pose(
                    self.recovery_pose, self.approach_pose,
                    minimum_jerk(index / float(max(1, APPROACH_FRAMES - 1))),
                )
                for index in range(APPROACH_FRAMES)
            ]
            self.cumotion_diagnostics["planned_segments"].append({
                "name": "recovery_to_approach",
                "sample_count": len(approach_samples),
                "status": "validated_minimum_jerk_fallback",
                "cumotion_error": repr(exc),
            })
        TASK_SEQUENCE.set_path("approach_above_cube", approach_samples)
        self._time_scale_sequence_to_limits()
        self._cumotion_transport_pending = True
        self.planner_details["cumotion"] = self.cumotion_diagnostics

    def replan_lift_from_post_close_cube(self) -> None:
        """Replan loaded motion using the cube pose measured after closing.

        Side Effects:
            Updates lift and transport paths, task poses, and timing when the
            grasped cube differs from the pre-grasp perception estimate.

        Raises:
            RuntimeError: If no safe lift/transport alternative can be planned.
        """
        original_lift_pose = list(self.lift_pose)
        super().replan_lift_from_post_close_cube()
        if not getattr(self, "_cumotion_transport_pending", False):
            return
        try:
            transport_samples = self.plan_cumotion_segment(
                "loaded_transport", self.lift_pose, self.place_above_pose,
            )
            maximum_samples = TRANSPORT_FRAMES * 2
            if len(transport_samples) > maximum_samples:
                raise RuntimeError(
                    "cuMotion loaded transport exceeds the validated duration "
                    f"limit: {len(transport_samples)} > {maximum_samples} samples"
                )
        except Exception as exc:
            self.lift_pose = original_lift_pose
            self._cumotion_transport_pending = False
            carb.log_warn(
                "Loaded-transport replan failed; retaining preflight "
                f"lift/transport path: {exc}"
            )
            if self.attempts:
                self.attempts[-1].setdefault("post_close_lift_replan", []).append({
                    "ok": False,
                    "fallback": "preflight_validated_lift_and_transport",
                    "reason": repr(exc),
                })
            return
        TASK_SEQUENCE.config.transport_frames = max(
            TASK_SEQUENCE.config.transport_frames, len(transport_samples),
        )
        TASK_SEQUENCE.set_path("transport", transport_samples)
        self._cumotion_transport_pending = False
        self.planner_details["cumotion"] = self.cumotion_diagnostics

    def finish(self, passed: bool, reason=None) -> None:
        """Finalize execution and append cuMotion diagnostics to its report.

        Args:
            passed: Whether full task verification succeeded.
            reason: Optional stable failure reason.

        Side Effects:
            Persists planner diagnostics after base-controller finalization and
            releases planner resources associated with the completed attempt.
        """
        super().finish(passed, reason)
        try:
            result = json.loads(OUT.read_text(encoding="utf-8"))
        except Exception:
            return
        result["script"] = "pick_place_controller.py"
        result["arm"] = ARM_NAME
        result["planner"] = self.planner_mode
        result["cumotion_diagnostics"] = self.cumotion_diagnostics
        result["trajectory_profile"] = (
            "cumotion_graph_minimal_time_free_space_plus_constrained_contact_phases"
        )
        write_json_atomic(OUT, result)
