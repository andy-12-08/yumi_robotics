"""Repeated physical validation of all strategy-expanded target-side candidates."""

import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts"
sys.path.insert(0, str(SCRIPTS / "ideal_robotic_system"))
from bridge_client import send

SWEEP = ROOT / "right_arm_beyond_target_expanded_strategy_10mm.json"
OVERRIDE = ROOT / "ideal_robotic_system_experiment_config.json"
RESULT = ROOT / "final_autonomous_pick_place_result.json"
READY = ROOT / "final_autonomous_pick_place_ready.json"
REPORT = ROOT / "beyond_target_physical_frontier_validation.json"
STOP = SCRIPTS / "ideal_robotic_system" / "stop_timeline.py"
START = SCRIPTS / "ideal_robotic_system" / "start_timeline.py"
LOADER = SCRIPTS / "run_expanded_pickup_experiment.py"


def write_json(path, payload):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def wait_for_result(run_id, timeout_s=300):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if RESULT.exists():
            try:
                payload = json.loads(RESULT.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                time.sleep(0.2)
                continue
            if payload.get("run_id") == run_id:
                return payload
        time.sleep(0.2)
    raise TimeoutError(f"No result for {run_id} in {timeout_s}s")


def bridge(script, timeout_s=30):
    return send(ROOT, "run_file", script, timeout_s=timeout_s)


def run_once(label, xy, trial):
    write_json(OVERRIDE, {"forced_initial_cube_xy": list(xy)})
    bridge(STOP, 15)
    time.sleep(0.3)
    if not bridge(LOADER, 30).get("ok"):
        raise RuntimeError("Experiment controller did not load")
    run_id = json.loads(READY.read_text(encoding="utf-8"))["run_id"]
    bridge(START, 15)
    result = wait_for_result(run_id)
    bridge(STOP, 15)
    observations = result.get("observations") or []
    positions = [item.get("observation", {}).get("position_m") for item in observations]
    positions = [position for position in positions if isinstance(position, (list, tuple)) and len(position) >= 2]
    perception_error = min(
        (((position[0] - xy[0]) ** 2 + (position[1] - xy[1]) ** 2) ** 0.5 for position in positions),
        default=None,
    )
    camera_valid = perception_error is not None and perception_error <= 0.010
    return {
        "label": label, "xy_m": list(xy), "trial": trial, "run_id": run_id,
        "passed": bool(result.get("passed")) and camera_valid,
        "controller_passed": bool(result.get("passed")),
        "camera_evidence_valid": camera_valid, "perception_error_m": perception_error,
        "failure_reason": result.get("failure_reason"),
        "selected_pick_orientation": (result.get("planner_details") or {}).get("selected_pick_orientation"),
        "final_place_xy_error_m": result.get("final_place_xy_error_m"),
    }


def main():
    candidates = [tuple(item["xy_m"]) for item in json.loads(SWEEP.read_text(encoding="utf-8"))["feasible"]]
    existing = json.loads(REPORT.read_text(encoding="utf-8")) if REPORT.exists() else {}
    outcomes = []
    try:
        for index, xy in enumerate(candidates, 1):
            label = f"candidate_{index:02d}"
            rows = [row for row in outcomes if row["label"] == label]
            if len(rows) >= 3 or (rows and not rows[-1]["passed"]):
                continue
            for trial in range(len(rows) + 1, 4):
                row = run_once(label, xy, trial)
                outcomes.append(row)
                write_json(REPORT, {"complete": False, "candidate_points": candidates, "outcomes": outcomes})
                print(f"{label} {xy} trial={trial} passed={row['passed']}", flush=True)
                if not row["passed"]:
                    break
        qualified = {
            f"candidate_{index:02d}": len(rows := [row for row in outcomes if row["label"] == f"candidate_{index:02d}"]) == 3 and all(row["passed"] for row in rows)
            for index in range(1, len(candidates) + 1)
        }
        write_json(REPORT, {"complete": True, "candidate_points": candidates, "qualified": qualified, "outcomes": outcomes})
        print(json.dumps(qualified, indent=2), flush=True)
    finally:
        if OVERRIDE.exists():
            OVERRIDE.unlink()
        try:
            bridge(STOP, 15)
        except Exception:
            pass


if __name__ == "__main__":
    main()
