"""Single production launch workflow shared by both YuMi arms."""

import asyncio
from uuid import uuid4

import omni.kit.app
import omni.timeline
import omni.usd
from .arm_profile import get_arm_profile
from .configuration import PROJECT_ROOT, load_production_config
from .core.control import JointPositionCommand, RobotCommand
from controller_lifecycle import release_controller

from .controller import create_controller, load_backend
from .isaac.scene import set_arm_pose
from atomic_json import write_json_atomic
from .runtime_state import runtime_state


RESULT_DIR = PROJECT_ROOT / ".runtime" / "results"
ACTIVE_RUN_PATH = PROJECT_ROOT / ".runtime" / "active_production_run.json"
RGBD_DIAGNOSTICS_PATH = PROJECT_ROOT / ".runtime" / "rgbd_estimator_diagnostics.json"


def _begin_run(arm: str, run_id: str, initial_cube_xy_m):
    """Initialize authoritative status and discard stale fixed-name evidence.

    Args:
        arm: Selected arm name.
        run_id: Unique production-cycle identifier.
        initial_cube_xy_m: Requested cube XY position in metres.

    Returns:
        Submitted-state payload written to the active-run status file.
    """
    for path in (
        RESULT_DIR / f"final_autonomous_pick_place_{arm}_ready.json",
        RESULT_DIR / f"final_autonomous_pick_place_{arm}_result.json",
        RGBD_DIAGNOSTICS_PATH,
    ):
        try:
            path.unlink(missing_ok=True)
        except OSError:
            pass
    payload = {
        "run_id": run_id,
        "arm": arm,
        "initial_cube_xy_m": list(initial_cube_xy_m),
        "status": "submitted",
    }
    write_json_atomic(ACTIVE_RUN_PATH, payload)
    runtime_state().production_cycle_status = payload
    return payload


def _complete_run(run_id: str, arm: str, passed: bool, returned_to_park: bool, reason=None):
    """Publish terminal task and parking status for one production run.

    Args:
        run_id: Unique production-cycle identifier.
        arm: Arm that executed the cycle.
        passed: Whether pick-and-place verification succeeded.
        returned_to_park: Whether the arm safely reached its fixed park pose.
        reason: Optional failure reason.
    """
    payload = {
        "run_id": run_id,
        "arm": arm,
        "status": "completed" if passed else "failed",
        "task_passed": bool(passed),
        "returned_to_park": bool(returned_to_park),
        "reason": reason,
    }
    write_json_atomic(ACTIVE_RUN_PATH, payload)
    runtime_state().production_cycle_status = payload


async def run(arm: str, initial_cube_xy_m, run_id: str):
    """Execute one arm cycle and return the selected arm to fixed park.

    Args:
        arm: Selected logical arm name.
        initial_cube_xy_m: Expected cube XY position in metres.
        run_id: Unique identifier used by status and result reporting.

    Returns:
        Controller instance after task completion and parking.

    Side Effects:
        Resets the scene, runs simulation callbacks, and publishes terminal status.
    """
    config = load_production_config()
    profile = get_arm_profile(arm)
    left_profile = get_arm_profile("left")
    right_profile = get_arm_profile("right")
    backend = load_backend(arm)
    app = omni.kit.app.get_app()
    stage = omni.usd.get_context().get_stage()
    timeline = omni.timeline.get_timeline_interface()

    await _prepare_scene(app, stage, timeline, backend, left_profile, right_profile)

    backend, controller, profile = create_controller(
        profile.name, initial_cube_xy_m, production_run_id=run_id
    )
    controller.run_id = run_id
    try:
        controller.prepare()
    finally:
        backend.PRODUCTION_INITIAL_CUBE_XY = None
    controller.timeline.play()
    return_path, return_plan_error = await _await_execution(app, controller, backend, profile)
    task_passed = bool(getattr(controller, "production_task_passed", False))
    task_reason = getattr(controller, "production_task_reason", None)

    try:
        await _return_to_park(
            app, controller, backend, profile, return_path, return_plan_error
        )
    except Exception as exc:
        park_reason = f"return_to_park_failed:{exc}"
        combined_reason = (
            f"{task_reason}; {park_reason}" if task_reason else park_reason
        )
        _complete_run(run_id, profile.name, False, False, combined_reason)
        return controller

    _complete_run(run_id, profile.name, task_passed, True, task_reason)
    runtime_state().production_cycle_status["configuration_name"] = config.name
    return controller


async def _prepare_scene(app, stage, timeline, backend, left_profile, right_profile):
    """Stop stale control and restore both arms before controller creation.

    Args:
        app: Isaac application update interface.
        stage: Active USD stage.
        timeline: Isaac timeline interface.
        backend: Active arm backend module.
        left_profile: Validated left-arm profile.
        right_profile: Validated right-arm profile.

    Side Effects:
        Stops playback, releases prior controllers, commands both ready poses,
        and advances rendering so USD and Fabric agree.
    """
    state = runtime_state()
    release_controller(state.controllers.get("left"))
    release_controller(state.controllers.get("right"))
    # Reconstruct scene prims only while stopped. Removing and redefining the
    # cube at the same path during playback can leave Fabric rendering the
    # preceding transform even though USD contains the new transform.
    timeline.stop()
    for _ in range(10):
        await app.next_update_async()
    set_arm_pose(
        stage, left_profile.joint_names, left_profile.ready_pose_deg, update_state=True
    )
    set_arm_pose(
        stage, right_profile.joint_names, right_profile.ready_pose_deg, update_state=True
    )
    for _ in range(5):
        await app.next_update_async()


async def _await_execution(app, controller, backend, profile):
    """Advance execution while opportunistically planning the final retreat.

    Args:
        app: Isaac application update interface.
        controller: Active production controller.
        backend: Active arm backend module.
        profile: Selected arm profile.

    Returns:
        Optional planned return path and optional exception captured while planning.
    """
    return_path = None
    return_plan_error = None
    while not controller.done:
        if return_path is None and return_plan_error is None and controller.phase == "retreat":
            try:
                return_goal = _nearest_equivalent_goal(
                    profile.ready_pose_deg,
                    controller.place_above_pose,
                    backend.JOINT_LIMITS_DEG,
                )
                return_path = controller.plan_cumotion_segment(
                    f"{profile.name}_retreat_to_fixed_park",
                    controller.place_above_pose,
                    return_goal,
                )
                backend.TASK_SEQUENCE.set_path("final_settle", return_path)
            except Exception as exc:
                return_plan_error = exc
        await app.next_update_async()
    return return_path, return_plan_error


async def _return_to_park(app, controller, backend, profile, return_path, return_plan_error):
    """Plan any missing retreat and command the validated fixed park path.

    Args:
        app: Isaac application update interface.
        controller: Completed production controller.
        backend: Active arm backend module.
        profile: Selected arm profile containing the fixed park pose.
        return_path: Optional path preplanned during task retreat.
        return_plan_error: Optional preplanning exception to propagate.

    Raises:
        RuntimeError: If a required return path could not be planned safely.
    """
    return_goal = _nearest_equivalent_goal(
        profile.ready_pose_deg, controller.last_command_pose, backend.JOINT_LIMITS_DEG
    )
    if not controller.started:
        set_arm_pose(
            controller.stage,
            profile.joint_names,
            profile.ready_pose_deg,
            update_state=True,
        )
        controller.last_command_pose = list(profile.ready_pose_deg)
        for _ in range(2):
            await app.next_update_async()
        return

    already_at_park = return_path is not None and all(
        abs(float(actual) - float(goal)) <= 0.25
        for actual, goal in zip(controller.last_command_pose, return_goal)
    )
    if return_path is None:
        if return_plan_error is not None:
            raise RuntimeError(
                f"Preplanned return to fixed park failed: {return_plan_error}"
            ) from return_plan_error
        return_path = controller.plan_cumotion_segment(
            f"{profile.name}_retreat_to_fixed_park",
            controller.last_command_pose,
            return_goal,
        )
    if not already_at_park:
        controller.safety_guard.reset(controller.last_command_pose, backend.GRIPPER_OPEN)
        for pose in return_path:
            command = RobotCommand(
                arm=JointPositionCommand(positions_deg=tuple(pose)),
                gripper=backend.gripper_command(backend.GRIPPER_OPEN),
            )
            controller.robot_controller.apply(command)
            controller.last_command_pose = list(pose)
            await app.next_update_async()


def _nearest_equivalent_goal(goal_deg, reference_deg, joint_limits_deg):
    """Choose limit-valid periodic equivalents nearest a reference pose.

    Args:
        goal_deg: Calibrated target joint angles in degrees.
        reference_deg: Current/reference joint angles in degrees.
        joint_limits_deg: Inclusive lower and upper limits for each joint.

    Returns:
        Equivalent target pose minimizing per-joint angular travel.
    """
    result = []
    for goal, reference, limits in zip(goal_deg, reference_deg, joint_limits_deg):
        candidates = [
            float(goal) + 360.0 * turn
            for turn in range(-2, 3)
            if limits[0] <= float(goal) + 360.0 * turn <= limits[1]
        ]
        result.append(
            min(candidates, key=lambda candidate: abs(candidate - reference))
            if candidates else float(goal)
        )
    return result


def launch(arm: str, initial_cube_xy_m, selection=None):
    """Schedule one asynchronous production cycle if no cycle is active.

    Args:
        arm: Selected logical arm name.
        initial_cube_xy_m: Expected initial cube XY position in metres.
        selection: Optional automatic-dispatch diagnostics.

    Returns:
        Accepted submission metadata, or a rejection explaining that another
        production cycle remains active.
    """
    old_task = runtime_state().production_task
    if old_task is not None and not old_task.done():
        return {
            "accepted": False,
            "arm": arm,
            "message": "A production cycle is already running; wait for it to finish",
        }
    initial_cube_xy_m = tuple(float(value) for value in initial_cube_xy_m)
    run_id = f"production-{uuid4().hex}"
    _begin_run(arm, run_id, initial_cube_xy_m)
    task = asyncio.ensure_future(run(arm, initial_cube_xy_m, run_id))
    runtime_state().production_task = task

    def record_unhandled_failure(completed_task):
        """Publish cancellation or exceptions escaping asynchronous execution.

        Args:
            completed_task: Finished asyncio task associated with this run.

        Side Effects:
            Replaces active-run status with a terminal failure when the task was
            cancelled or raised outside normal controller reporting.
        """
        if completed_task.cancelled():
            _complete_run(run_id, arm, False, False, "production_task_cancelled")
            return
        exception = completed_task.exception()
        if exception is not None:
            _complete_run(run_id, arm, False, False, repr(exception))

    task.add_done_callback(record_unhandled_failure)
    submission = {
        "accepted": True,
        "run_id": run_id,
        "arm": arm,
        "initial_cube_xy_m": list(initial_cube_xy_m),
        "position_source": "automatic_qualified_workspace_dispatch",
        "message": "Production cycle submitted",
    }
    if selection is not None:
        submission["selection"] = selection
    runtime_state().production_submission = submission
    return submission
