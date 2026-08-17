"""Report the live state of the asynchronous task-space capture."""
import builtins
import json
from pathlib import Path
import omni.timeline

root = Path(__file__).resolve().parents[1]
task = getattr(builtins, "_yumi_task_target_capture_task", None)
controller = getattr(builtins, "_yumi_final_autonomous_pick_place", None)
data = {
    "task_exists": task is not None,
    "task_done": bool(task.done()) if task is not None else None,
    "task_cancelled": bool(task.cancelled()) if task is not None else None,
    "phase": str(getattr(controller, "phase", None)),
    "attempt_frame": int(getattr(controller, "attempt_frame", -1)),
    "camera_warmup_frame": int(getattr(controller, "camera_warmup_frame", -1)),
    "frame": int(getattr(controller, "frame", -1)),
    "controller_done": bool(getattr(controller, "done", False)),
    "subscription_exists": getattr(controller, "subscription", None) is not None,
    "timeline_is_playing": bool(omni.timeline.get_timeline_interface().is_playing()),
}
if task is not None and task.done() and not task.cancelled():
    try:
        data["exception"] = repr(task.exception())
    except Exception as exc:
        data["exception_read_error"] = repr(exc)
(root / "task_space_capture_live_status.json").write_text(json.dumps(data, indent=2), encoding="utf-8")
