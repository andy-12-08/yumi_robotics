"""Physically validate screened target-side pickup frontier points."""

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
REPORT = ROOT / "target_side_frontier_physical_validation.json"
STOP = SCRIPTS / "ideal_robotic_system" / "stop_timeline.py"
START = SCRIPTS / "ideal_robotic_system" / "start_timeline.py"
LOADER = SCRIPTS / "run_expanded_pickup_experiment.py"
POINTS = {
    "left_shoulder": (0.345, -0.090),
    "top_left": (0.360, -0.085),
    "top_center": (0.370, -0.085),
    "top_right": (0.375, -0.085),
    "right_shoulder": (0.385, -0.090),
}


def bridge_send(command, script, timeout_s):
    last_error = None
    for _ in range(3):
        try:
            return send(ROOT, command, script, timeout_s=timeout_s)
        except TimeoutError as exc:
            last_error = exc
            time.sleep(2.0)
    raise last_error


def atomic_json(path, payload):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def run_once(label, xy, trial):
    atomic_json(OVERRIDE, {"forced_initial_cube_xy": list(xy)})
    bridge_send("run_file", STOP, timeout_s=15)
    time.sleep(0.3)
    loaded = bridge_send("run_file", LOADER, timeout_s=30)
    if not loaded.get("ok"):
        raise RuntimeError(loaded)
    ready = json.loads(READY.read_text(encoding="utf-8"))
    run_id = ready["run_id"]
    bridge_send("run_file", START, timeout_s=15)
    result = wait_for_result(RESULT, run_id, 180)
    bridge_send("run_file", STOP, timeout_s=15)
    observations = result.get("observations") or []
    perceived = observations[-1].get("observation", {}).get("position_m") if observations else None
    error = (((perceived[0]-xy[0])**2 + (perceived[1]-xy[1])**2)**0.5 if perceived else None)
    passed = bool(result.get("passed")) and error is not None and error <= 0.010
    return {
        "label": label, "xy_m": list(xy), "trial": trial, "run_id": run_id,
        "passed": passed, "controller_passed": bool(result.get("passed")),
        "perception_error_m": error, "failure_reason": result.get("failure_reason"),
        "selected_pick_orientation": (result.get("planner_details") or {}).get("selected_pick_orientation"),
        "final_place_xy_error_m": result.get("final_place_xy_error_m"),
    }


def main():
    existing = json.loads(REPORT.read_text(encoding="utf-8")) if REPORT.exists() else {}
    outcomes = list(existing.get("outcomes") or [])
    qualified = {}
    try:
        for label, xy in POINTS.items():
            rows = [item for item in outcomes if item["label"] == label and item.get("passed")]
            if len(rows) >= 3:
                qualified[label] = True
                continue
            for trial in range(len(rows) + 1, 4):
                item = run_once(label, xy, trial)
                outcomes.append(item)
                rows.append(item)
                atomic_json(REPORT, {"complete": False, "outcomes": outcomes})
                print(f"{label} trial={trial} passed={item['passed']}", flush=True)
                if not item["passed"]:
                    break
            qualified[label] = len(rows) == 3 and all(row["passed"] for row in rows)
        atomic_json(REPORT, {"complete": True, "qualified": qualified, "outcomes": outcomes})
        print(json.dumps(qualified, indent=2), flush=True)
    finally:
        if OVERRIDE.exists():
            OVERRIDE.unlink()
        try:
            bridge_send("run_file", STOP, timeout_s=15)
        except Exception:
            pass


if __name__ == "__main__":
    main()
