"""Safety-gated Isaac update-loop and retry orchestration."""

import json
from typing import Any, Callable

import carb
from pydantic import BaseModel, ConfigDict, Field
from manipulation.tasks import PickPlaceProgress, PickPlaceTaskOrchestrator

from pick_place.core.control import JointPositionCommand, RobotCommand


class ExecutionConfig(BaseModel):
    """Provide validated limits and collaborators for frame execution."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    camera_warmup_frames: int = Field(gt=0)
    maximum_camera_startup_frames: int = Field(gt=0)
    maximum_camera_refreshes: int = Field(ge=0)
    camera_refresh_frame: int = Field(gt=0)
    maximum_attempts: int = Field(gt=0)
    gripper_open_m: float
    recovery: Any
    gripper_command: Callable[[float], Any]
    phase_boundary_frames: Callable[[], set[int]]
    total_task_frames: Callable[[], int]


class ExecutionCoordinator:
    """Advance perception startup, execution, recovery, and completion."""

    def __init__(self, config: ExecutionConfig) -> None:
        """Initialize frame execution from validated limits and collaborators.

        Args:
            config: Camera, retry, gripper, recovery, and timing dependencies.
        """
        self.config = config
        self.orchestrator = PickPlaceTaskOrchestrator()

    def start_after_camera_warmup(self, owner: Any) -> bool:
        """Attempt perception and planning after bounded camera warmup.

        Args:
            owner: Active controller whose startup state is advanced.

        Returns:
            ``True`` when planning succeeds; ``False`` while collecting frames
            or after a terminal startup failure has been handled.

        Side Effects:
            Records distinct camera/planning errors, refreshes stale cameras,
            starts supervision, or safely finalizes an exhausted startup.
        """
        c = self.config
        owner.ready_for_play = False
        owner.phase = "camera_warmup"
        owner.camera_warmup_frame += 1
        if owner.camera_warmup_frame < c.camera_warmup_frames:
            return False
        observations_before = len(owner.observations)
        try:
            owner.plan_from_perception(update_state=False)
        except Exception as exc:
            planning_failed = len(owner.observations) > observations_before
            errors = owner.planning_startup_errors if planning_failed else owner.camera_errors
            message = repr(exc)
            if not errors or errors[-1]["error"] != message:
                errors.append({"update_frame": owner.camera_warmup_frame, "error": message})
            if planning_failed:
                owner.planning_startup_failure_count += 1
            if planning_failed and owner.planning_startup_failure_count >= 3:
                carb.log_error(f"Startup planning failed safely: {exc}")
                owner.finish(False, f"planning_startup_failed:{exc}")
                owner.timeline.pause()
                return False
            if (
                not planning_failed
                and owner.startup_camera_refreshes < c.maximum_camera_refreshes
                and owner.camera_warmup_frame >= c.camera_refresh_frame
            ):
                self.refresh_startup_camera(owner)
                return False
            if owner.camera_warmup_frame < c.maximum_camera_startup_frames:
                return False
            if owner.planning_startup_errors:
                reason = owner.planning_startup_errors[-1]["error"]
                failure = f"planning_startup_failed:{reason}"
                carb.log_error(f"Startup planning failed safely: {reason}")
            else:
                failure = f"rgbd_startup_failed:{exc}"
                carb.log_error(f"RGB-D startup perception failed safely: {exc}")
            owner.finish(False, failure)
            owner.timeline.pause()
            return False
        owner.started = True
        owner.supervisor.start()
        owner.sample("rgbd_ready_and_play_started")
        return True

    @staticmethod
    def refresh_startup_camera(owner: Any) -> None:
        """Rebuild a stale render product during bounded startup recovery.

        Args:
            owner: Active controller owning camera and warmup counters.
        """
        owner.startup_camera_refreshes += 1
        owner._replace_rgbd_camera()
        owner.camera_warmup_frame = 0

    def process_recovery(self, owner: Any) -> bool:
        """Advance recovery perception and restore safe gripper state.

        Args:
            owner: Active controller containing recovery and robot services.

        Returns:
            ``True`` when recovery consumed the update; otherwise ``False``.
        """
        c = self.config
        if not c.recovery.active:
            return False
        try:
            if not owner.try_recovery_perception():
                return True
        except Exception as exc:
            carb.log_error(f"Recovery perception failed safely: {exc}")
            owner.finish(False, f"perception_recovery_rejected:{exc}")
            owner.timeline.pause()
            return True
        owner.robot_controller.command_gripper(
            c.gripper_command(c.gripper_open_m)
        )
        owner.safety_guard.reset(owner.last_command_pose, c.gripper_open_m)
        return True

    def command_current_frame(self, owner: Any) -> bool:
        """Apply one trajectory command after all safety checks pass.

        Args:
            owner: Active controller providing state, trajectory, and adapters.

        Returns:
            ``True`` after successful command application; ``False`` after a
            safety rejection has finalized and paused the task.
        """
        cell = owner.cell_safety_interlock.check(owner.cell_safety_state)
        if not cell.allowed:
            owner.safety_events.append({
                "frame": owner.frame, "attempt": owner.attempt,
                "phase": owner.phase, "reason": cell.reason,
                "layer": "simulated_cell_safety_interlock",
            })
            owner.finish(False, f"cell_safety_interlock:{cell.reason}")
            owner.timeline.pause()
            return False
        pose, gripper = owner.attempt_pose()
        safety = owner.safety_guard.accept(pose, gripper)
        if not safety.allowed:
            event = {
                "frame": owner.frame, "attempt": owner.attempt,
                "phase": owner.phase, "reason": safety.reason,
                "joint_index": safety.joint_index, "value": safety.value,
            }
            owner.safety_events.append(event)
            carb.log_error(f"YuMi application safety interlock: {json.dumps(event)}")
            owner.finish(False, f"application_safety_interlock:{safety.reason}")
            owner.timeline.pause()
            return False
        owner.robot_controller.apply(RobotCommand(
            arm=JointPositionCommand(positions_deg=tuple(pose)),
            gripper=self.config.gripper_command(gripper),
        ))
        owner.last_command_pose = list(pose)
        return True

    def handle_retry(self, owner: Any, final_phase: bool = False) -> bool:
        """Resolve physical verification into recovery or terminal completion.

        Args:
            owner: Active controller containing verification and recovery state.
            final_phase: Whether verification occurs after final settling.

        Returns:
            ``True`` when retry/completion consumed the update; otherwise
            ``False`` so normal execution can continue.
        """
        retry, reason = owner.should_retry()
        if not retry:
            if final_phase:
                owner.finish(True, reason)
                return True
            return False
        if not final_phase and owner.phase == "final_settle":
            return False
        owner.sample(reason)
        if owner.attempt < self.config.maximum_attempts:
            owner.begin_recovery_perception()
        else:
            owner.finish(False, reason)
        return True

    def on_update(self, owner: Any) -> None:
        """Advance one Isaac update through startup, recovery, and execution.

        Args:
            owner: Active pick-and-place controller updated by the Kit callback.

        Side Effects:
            Applies robot commands, records evidence, advances counters, and
            may pause or finalize the control task.
        """
        running = owner.timeline.is_playing()
        runtime_allowed = (
            owner.supervisor.check_runtime(owner.frame, owner.attempt)
            if running and not owner.done and owner.started
            else True
        )
        transition = self.orchestrator.next_transition(PickPlaceProgress(
            running=running,
            done=owner.done,
            was_running=owner.was_playing,
            ready_for_run=owner.ready_for_play,
            started=owner.started,
            runtime_allowed=runtime_allowed,
            recovery_active=bool(self.config.recovery.active),
            frame=owner.frame,
            attempt=owner.attempt,
        ))
        if transition.step == "inactive":
            return
        if transition.step == "initialize":
            owner.was_playing = True
            if not owner.ready_for_play:
                owner.reset_scene_for_next_play(stop_timeline=False)
            if not owner.started:
                self.start_after_camera_warmup(owner)
            return
        if transition.step == "start_perception":
            self.start_after_camera_warmup(owner)
            return
        if transition.step == "runtime_fault":
            owner.finish(False, owner.supervisor.faults[-1].code)
            owner.timeline.pause()
            return
        if transition.step == "recover":
            self.process_recovery(owner)
            return
        if not self.command_current_frame(owner):
            return
        if owner.attempt_frame in self.config.phase_boundary_frames():
            owner.sample("boundary")
        if self.handle_retry(owner):
            return
        owner.frame += 1
        owner.attempt_frame += 1
        if owner.attempt_frame >= self.config.total_task_frames():
            self.handle_retry(owner, final_phase=True)
