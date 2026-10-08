"""Perception-driven planning and attempt initialization."""

from typing import Any, Callable

from pydantic import BaseModel, ConfigDict

from pick_place.core.control import JointPositionCommand
from pick_place.core.perception import validate_observation
from pick_place.kinematics import vector_distance


class AttemptCoordinatorConfig(BaseModel):
    """Provide immutable planning dependencies and qualified task metadata."""

    model_config = ConfigDict(frozen=True, arbitrary_types_allowed=True)

    object_id: str
    object_prim_path: str
    observation_policy: Any
    anchor_pick_xy_m: tuple[float, float]
    observation_pose_deg: tuple[float, ...]
    placement_xy: Callable[[], list[float]]
    planner_mode: str
    ik_planner: Any
    plan_composer: Any
    preflight: Any
    in_workspace: Callable[[Any], bool]
    in_pickup_workspace: Callable[[Any], bool]


class PickPlaceAttemptCoordinator:
    """Observe an object, compose a safe plan, and initialize one attempt."""

    def __init__(self, config: AttemptCoordinatorConfig) -> None:
        """Store validated perception, planning, and workspace dependencies.

        Args:
            config: Immutable attempt-planning dependencies and metadata.
        """
        self.config = config

    def plan(self, controller: Any, update_state: bool = False) -> None:
        """Observe the object and install a fully validated task plan.

        Args:
            controller: Mutable execution controller receiving the plan.
            update_state: Synchronize the observation joint state before start.

        Raises:
            RuntimeError: If observation, IK, collision, or dynamics fails.
        """
        c = self.config
        observation = controller.perception.observe(c.object_id, c.object_prim_path)
        decision = validate_observation(observation, c.observation_policy)
        controller.observations.append({
            "observation": observation.model_dump(),
            "decision": decision.model_dump(),
        })
        if not decision.allowed:
            raise RuntimeError(f"Perception observation rejected: {decision.reason}")
        perceived_xy = [float(observation.position_m[0]), float(observation.position_m[1])]
        controller.current_perceived_xy = perceived_xy
        anchor_error_m = vector_distance(perceived_xy, c.anchor_pick_xy_m)
        c.ik_planner.sync_base_pose(controller.stage)
        try:
            plan = c.plan_composer.compose(
                observation.position_m,
                c.placement_xy(),
                controller.recovery_pose,
                anchor_error_m,
            )
        except Exception as exc:
            controller.planner_mode = "planning_failed_closed"
            controller.planner_details = {"failure_reason": repr(exc)}
            raise RuntimeError(f"Sequential Cartesian IK failed: {exc}") from exc
        self._apply_plan(controller, plan)
        self._validate_plan(controller)
        self._start(controller, perceived_xy, update_state)

    def _apply_plan(self, controller: Any, plan: Any) -> None:
        """Copy one immutable plan into mutable execution state.

        Args:
            controller: Mutable execution controller receiving the plan.
            plan: Validated Cartesian and joint-space task plan.
        """
        controller.approach_pose = list(plan.approach_pose)
        controller.pick_pose = list(plan.pick_pose)
        controller.lift_pose = list(plan.lift_pose)
        controller.place_above_pose = list(plan.place_above_pose)
        controller.place_pose = list(plan.place_pose)
        controller.descent_path = [list(row) for row in plan.descent_path]
        controller.pick_rotation = [list(row) for row in plan.pick_rotation]
        controller.pick_orientation_label = plan.orientation_label
        controller.planner_mode = self.config.planner_mode
        controller.planner_details = dict(plan.details)

    def _validate_plan(self, controller: Any) -> None:
        """Apply TCP, dynamics, and full-link safety checks.

        Args:
            controller: Controller containing the installed plan and evidence.

        Raises:
            RuntimeError: If any preflight policy rejects the plan.
        """
        segments = [
            ("recovery_to_approach", controller.last_command_pose, controller.approach_pose),
            ("approach_to_pick", controller.approach_pose, controller.pick_pose),
            ("pick_to_lift", controller.pick_pose, controller.lift_pose),
            ("lift_to_place_above", controller.lift_pose, controller.place_above_pose),
            ("place_above_to_place", controller.place_above_pose, controller.place_pose),
            ("place_to_retreat", controller.place_pose, controller.place_above_pose),
        ]
        preflight = self.config.preflight.validate_tcp(segments)
        controller.collision_preflight_reports.append(preflight.model_dump())
        if not preflight.allowed:
            raise RuntimeError(f"Collision preflight rejected plan: {preflight.reason}")
        if not controller.defer_dynamic_preflight():
            controller.validate_current_sequence_dynamics()
        link_report = self.config.preflight.validate_links(segments, controller.stage)
        controller.link_collision_reports.append(link_report.model_dump())
        if not link_report.allowed:
            raise RuntimeError(
                f"Full-link collision preflight rejected plan: {link_report.reason} "
                f"({link_report.link_a}, {link_report.link_b_or_obstacle})"
            )

    def _start(
        self,
        controller: Any,
        perceived_xy: list[float],
        update_state: bool,
    ) -> None:
        """Command the attempt origin and initialize evidence collection.

        Args:
            controller: Mutable controller beginning the attempt.
            perceived_xy: Perceived object XY used by the installed plan.
            update_state: Synchronize the observation joint state when true.
        """
        if update_state:
            controller.recovery_pose = list(self.config.observation_pose_deg)
            controller.robot_controller.command_arm(
                JointPositionCommand(positions_deg=self.config.observation_pose_deg),
                update_state=True,
            )
        else:
            controller.recovery_pose = list(controller.last_command_pose)
            controller.robot_controller.command_arm(
                JointPositionCommand(positions_deg=tuple(controller.recovery_pose))
            )
        controller.attempt += 1
        controller.attempt_frame = 0
        controller.lift_replanned_after_close = False
        controller.phase = "prepare"
        controller.attempts.append({
            "attempt": controller.attempt,
            "perceived_xy": perceived_xy,
            "perceived_xy_in_workspace": self.config.in_workspace(perceived_xy),
            "perceived_xy_in_pickup_workspace": self.config.in_pickup_workspace(perceived_xy),
            "pick_pose": controller.pick_pose,
            "approach_pose": controller.approach_pose,
            "lift_pose": controller.lift_pose,
            "place_above_pose": controller.place_above_pose,
            "place_pose": controller.place_pose,
            "planner": controller.planner_mode,
            "planner_details": controller.planner_details,
        })
