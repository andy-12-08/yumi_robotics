"""Re-test former outside-boundary failures after Cartesian descent improvement."""

import json
import os
import time
from pathlib import Path

from ideal_robotic_system.bridge_client import send
from ideal_robotic_system.validate_consecutive import wait_for_result


ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts"
OVERRIDE = ROOT / "ideal_robotic_system_experiment_config.json"
RESULT = ROOT / "final_autonomous_pick_place_result.json"
READY = ROOT / "final_autonomous_pick_place_ready.json"
REPORT = ROOT / "improved_descent_failure_revalidation.json"
STOP = SCRIPTS / "ideal_robotic_system" / "stop_timeline.py"
START = SCRIPTS / "ideal_robotic_system" / "start_timeline.py"
LOADER = SCRIPTS / "run_expanded_pickup_experiment.py"
CASES = {
    "outside_lower_left": (0.290, -0.250),
    "outside_far_left": (0.280, -0.200),
    "outside_top": (0.370, -0.095),
    "outside_far_right": (0.430, -0.185),
    "outside_upper_left": (0.340, -0.105),
}


def atomic_json(path, payload):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def run_once(label, xy, trial):
    atomic_json(OVERRIDE, {"forced_initial_cube_xy": list(xy)})
    send(ROOT, "run_file", STOP, timeout_s=10)
    time.sleep(0.3)
    loaded = send(ROOT, "run_file", LOADER, timeout_s=30)
    if not loaded.get("ok"):
        raise RuntimeError(loaded)
    ready = json.loads(READY.read_text(encoding="utf-8"))
    if not ready.get("ready"):
        return {"label": label, "xy_m": list(xy), "trial": trial, "passed": False,
                "controller_passed": False, "failure_reason": ready.get("message")}
    run_id = ready["run_id"]
    send(ROOT, "run_file", START, timeout_s=10)
    result = wait_for_result(RESULT, run_id, 140)
    send(ROOT, "run_file", STOP, timeout_s=10)
    observations = result.get("observations") or []
    perceived = observations[-1].get("observation", {}).get("position_m") if observations else None
    error = (((perceived[0] - xy[0]) ** 2 + (perceived[1] - xy[1]) ** 2) ** 0.5
             if perceived else float("inf"))
    camera_valid = bool(perceived) and error <= 0.010
    return {
        "label": label, "xy_m": list(xy), "trial": trial, "run_id": run_id,
        "passed": bool(result.get("passed")) and camera_valid,
        "controller_passed": bool(result.get("passed")), "camera_valid": camera_valid,
        "perception_error_m": error, "failure_reason": result.get("failure_reason"),
        "attempts_used": result.get("attempts_used"),
        "descent_strategy": (result.get("planner_details") or {}).get("descent_strategy"),
        "descent_waypoint_count": (result.get("planner_details") or {}).get("descent_waypoint_count"),
    }


def main():
    outcomes = []
    try:
        for label, xy in CASES.items():
            first = run_once(label, xy, 1)
            outcomes.append(first)
            print(f"{label} trial=1 passed={first['passed']} reason={first.get('failure_reason')}", flush=True)
            atomic_json(REPORT, {"complete": False, "outcomes": outcomes})
            if first["passed"]:
                for trial in (2, 3):
                    item = run_once(label, xy, trial)
                    outcomes.append(item)
                    print(f"{label} trial={trial} passed={item['passed']}", flush=True)
                    atomic_json(REPORT, {"complete": False, "outcomes": outcomes})
                    if not item["passed"]:
                        break
        summary = {}
        for label in CASES:
            rows = [item for item in outcomes if item["label"] == label]
            summary[label] = {"runs": len(rows), "passes": sum(bool(item["passed"]) for item in rows),
                              "qualified_3_of_3": len(rows) == 3 and all(item["passed"] for item in rows)}
        atomic_json(REPORT, {"complete": True, "summary": summary, "outcomes": outcomes})
        print(json.dumps(summary, indent=2), flush=True)
    finally:
        if OVERRIDE.exists():
            OVERRIDE.unlink()
        try:
            send(ROOT, "run_file", STOP, timeout_s=10)
        except Exception:
            pass


if __name__ == "__main__":
    main()
