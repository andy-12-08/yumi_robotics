"""Plan, validate, and execute one complete right-arm chip cycle."""

import json
from pathlib import Path
import time


PROJECT = Path(__file__).resolve().parents[1]
SCRIPTS = PROJECT / "scripts"
RUNTIME = PROJECT / ".runtime"
PLAN = RUNTIME / "right_cumotion_plan.json"
STATUS = RUNTIME / "right_cumotion_application_status.json"


def _run_component(filename: str) -> dict:
    path = (SCRIPTS / filename).resolve()
    if not path.is_relative_to(SCRIPTS.resolve()):
        raise RuntimeError(f"Component escaped scripts directory: {path}")
    namespace = {"__file__": str(path), "__name__": "__right_cumotion_application_component__"}
    exec(compile(path.read_text(encoding="utf-8"), str(path), "exec"), namespace, namespace)
    return namespace


started = time.time()
RUNTIME.mkdir(parents=True, exist_ok=True)
STATUS.write_text(json.dumps({"accepted": True, "state": "planning", "started_at_unix_s": started}, indent=2), encoding="utf-8")
try:
    for stale_name in ("right_reference_rim_lift_result.json", "right_reference_launch_error.json", "right_executor_callback_error.json"):
        stale_path = RUNTIME / stale_name
        if stale_path.exists():
            stale_path.unlink()
    _run_component("plan_right_pick_place_cumotion.py")
    plan = json.loads(PLAN.read_text(encoding="utf-8"))
    if not plan.get("passed", False):
        raise RuntimeError("right-arm cuMotion plan did not pass validation")
    STATUS.write_text(json.dumps({
        "accepted": True, "state": "executing", "started_at_unix_s": started,
        "planning_elapsed_s": time.time() - started, "plan": str(PLAN),
        "segments": len(plan.get("selected_segments", [])),
        "total_joint_length_rad": plan.get("total_joint_length_rad"),
    }, indent=2), encoding="utf-8")
    _run_component("run_right_reference_rim_lift.py")
except Exception as error:
    failure = {"accepted": False, "state": "failed_closed", "started_at_unix_s": started, "elapsed_s": time.time() - started, "error": repr(error)}
    STATUS.write_text(json.dumps(failure, indent=2), encoding="utf-8")
    CONNECTOR_RESULT = failure
    raise
else:
    CONNECTOR_RESULT = {
        "accepted": True, "message": "cuMotion plan validated; physical right-arm cycle started",
        "plan": str(PLAN), "status": str(STATUS),
        "result": str(RUNTIME / "right_reference_rim_lift_result.json"),
        "segments": len(plan.get("selected_segments", [])),
        "total_joint_length_rad": plan.get("total_joint_length_rad"),
    }
    BRIDGE_RESULT = CONNECTOR_RESULT
