"""Inspect the asynchronous left-arm runner after an apparent stall."""
import builtins

run = getattr(builtins, "_real_reference_rim_lift", None)
task = getattr(builtins, "_real_reference_launch_task", None)
CONNECTOR_RESULT = {
    "accepted": True,
    "runner_exists": run is not None,
    "phase": getattr(run, "phase", None),
    "frame": getattr(run, "frame", None),
    "tick": getattr(run, "tick", None),
    "done": getattr(run, "done", None),
    "launch_task_done": None if task is None else task.done(),
    "launch_task_exception": None if task is None or not task.done() else repr(task.exception()),
}
