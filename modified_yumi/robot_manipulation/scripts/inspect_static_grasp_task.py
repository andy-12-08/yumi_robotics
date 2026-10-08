"""Report the state of the asynchronous static-grasp validation task."""
import builtins

task = getattr(builtins, "_static_native_left_grasp", None)
CONNECTOR_RESULT = {
    "exists": task is not None,
    "done": None if task is None else task.done(),
    "cancelled": None if task is None else task.cancelled(),
    "exception": None if task is None or not task.done() or task.cancelled() else repr(task.exception()),
}
