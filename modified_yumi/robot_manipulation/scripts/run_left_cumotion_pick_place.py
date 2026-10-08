"""Plan, validate, and execute one complete left-arm chip cycle.

This is the application-level entry point.  The host launcher restores the
qualified initial USD before submitting this file.  Inside Isaac, planning is
completed against the live stage before the physical controller is allowed to
start.
"""

import json
from pathlib import Path
import time


PROJECT = Path(__file__).resolve().parents[1]
SCRIPTS = PROJECT / "scripts"
RUNTIME = PROJECT / ".runtime"
PLAN = RUNTIME / "left_cumotion_plan.json"
STATUS = RUNTIME / "left_cumotion_application_status.json"


def _run_component(filename: str) -> dict:
    """Execute one project component in an isolated connector-like namespace."""
    path = (SCRIPTS / filename).resolve()
    if not path.is_relative_to(SCRIPTS.resolve()):
        raise RuntimeError(f"Component escaped scripts directory: {path}")
    namespace = {
        "__file__": str(path),
        "__name__": "__left_cumotion_application_component__",
    }
    code = compile(path.read_text(encoding="utf-8"), str(path), "exec")
    exec(code, namespace, namespace)
    return namespace


started = time.time()
RUNTIME.mkdir(parents=True, exist_ok=True)
STATUS.write_text(json.dumps({
    "accepted": True,
    "state": "planning",
    "started_at_unix_s": started,
}, indent=2), encoding="utf-8")

try:
    # Stale completion files must never be mistaken for this cycle's result.
    for stale_name in (
        "real_reference_live_status.json",
        "real_reference_rim_lift_result.json",
        "real_reference_launch_error.json",
    ):
        stale_path = RUNTIME / stale_name
        if stale_path.exists():
            stale_path.unlink()
    planning_namespace = _run_component("plan_left_pick_place_cumotion.py")
    plan = json.loads(PLAN.read_text(encoding="utf-8"))
    if not plan.get("passed", False):
        raise RuntimeError("cuMotion plan did not pass endpoint/continuity validation")

    STATUS.write_text(json.dumps({
        "accepted": True,
        "state": "executing",
        "started_at_unix_s": started,
        "planning_elapsed_s": time.time() - started,
        "plan": str(PLAN),
        "segments": len(plan.get("selected_segments", [])),
        "total_joint_length_rad": plan.get("total_joint_length_rad"),
    }, indent=2), encoding="utf-8")

    execution_namespace = _run_component("run_real_reference_rim_lift.py")
except Exception as error:
    failure = {
        "accepted": False,
        "state": "failed_closed",
        "started_at_unix_s": started,
        "elapsed_s": time.time() - started,
        "error": repr(error),
    }
    STATUS.write_text(json.dumps(failure, indent=2), encoding="utf-8")
    CONNECTOR_RESULT = failure
    raise
else:
    CONNECTOR_RESULT = {
        "accepted": True,
        "message": "cuMotion plan validated; physical left-arm cycle started",
        "plan": str(PLAN),
        "status": str(STATUS),
        "result": str(RUNTIME / "real_reference_rim_lift_result.json"),
        "segments": len(plan.get("selected_segments", [])),
        "total_joint_length_rad": plan.get("total_joint_length_rad"),
    }
    BRIDGE_RESULT = CONNECTOR_RESULT
