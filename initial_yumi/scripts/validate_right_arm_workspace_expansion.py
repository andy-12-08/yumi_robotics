"""Physically qualify every screened task-feasible cell outside the validated polygon."""

import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts"
sys.path.insert(0, str(SCRIPTS / "ideal_robotic_system"))
from bridge_client import send


def wait_for_result(result_path, run_id, timeout_s):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if result_path.exists():
            try:
                payload = json.loads(result_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                time.sleep(0.2)
                continue
            if payload.get("run_id") == run_id:
                return payload
        time.sleep(0.2)
    raise TimeoutError(f"No result for {run_id} within {timeout_s:.1f}s")

SWEEP = ROOT / "right_arm_full_task_workspace_25mm.json"
OVERRIDE = ROOT / "ideal_robotic_system_experiment_config.json"
RESULT = ROOT / "final_autonomous_pick_place_result.json"
READY = ROOT / "final_autonomous_pick_place_ready.json"
REPORT = ROOT / "right_arm_workspace_expansion_physical_validation.json"
STOP = SCRIPTS / "ideal_robotic_system" / "stop_timeline.py"
START = SCRIPTS / "ideal_robotic_system" / "start_timeline.py"
LOADER = SCRIPTS / "run_expanded_pickup_experiment.py"

BOUNDARY = [
    (0.285, -0.200), (0.290, -0.250), (0.330, -0.280), (0.360, -0.280),
    (0.380, -0.265), (0.395, -0.250), (0.410, -0.230), (0.430, -0.185),
    (0.425, -0.160), (0.415, -0.130), (0.400, -0.110), (0.385, -0.090),
    (0.375, -0.085), (0.370, -0.085), (0.360, -0.085), (0.345, -0.090),
    (0.330, -0.110), (0.310, -0.130), (0.305, -0.140),
]


def inside(point):
    x, y = point
    crossings = 0
    for a, b in zip(BOUNDARY, BOUNDARY[1:] + BOUNDARY[:1]):
        if (a[1] > y) != (b[1] > y):
            crossings += x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]
    return bool(crossings % 2)


def candidates():
    data = json.loads(SWEEP.read_text(encoding="utf-8"))
    return [tuple(item["xy_m"]) for item in data["feasible"] if not inside(item["xy_m"])]


def atomic_json(path, payload):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def bridge(script, timeout=30):
    error = None
    for _ in range(3):
        try:
            return send(ROOT, "run_file", script, timeout_s=timeout)
        except TimeoutError as exc:
            error = exc
            time.sleep(2)
    raise error


def run_once(label, xy, trial):
    atomic_json(OVERRIDE, {"forced_initial_cube_xy": list(xy)})
    bridge(STOP, 15)
    time.sleep(0.3)
    loaded = bridge(LOADER, 30)
    if not loaded.get("ok"):
        raise RuntimeError(loaded)
    ready = json.loads(READY.read_text(encoding="utf-8"))
    run_id = ready["run_id"]
    bridge(START, 15)
    result = wait_for_result(RESULT, run_id, 600)
    bridge(STOP, 15)
    observations = result.get("observations") or []
    perceived = observations[-1].get("observation", {}).get("position_m") if observations else None
    error = (((perceived[0] - xy[0]) ** 2 + (perceived[1] - xy[1]) ** 2) ** 0.5
             if perceived else None)
    camera_valid = error is not None and error <= 0.010
    return {
        "label": label, "xy_m": list(xy), "trial": trial, "run_id": run_id,
        "passed": bool(result.get("passed")) and camera_valid,
        "controller_passed": bool(result.get("passed")), "camera_evidence_valid": camera_valid,
        "perception_error_m": error, "failure_reason": result.get("failure_reason"),
        "selected_pick_orientation": (result.get("planner_details") or {}).get("selected_pick_orientation"),
        "final_place_xy_error_m": result.get("final_place_xy_error_m"),
    }


def main():
    points = candidates()
    saved = json.loads(REPORT.read_text(encoding="utf-8")) if REPORT.exists() else {}
    outcomes = list(saved.get("outcomes") or [])
    # Guard-only rejections are infrastructure exclusions, not physical results.
    outcomes = [r for r in outcomes if r.get("failure_reason") != "initial_cube_outside_validated_pickup_workspace"]
    try:
        for index, xy in enumerate(points, 1):
            label = f"outside_{index:02d}"
            rows = [r for r in outcomes if r["label"] == label]
            if len(rows) >= 3 or (rows and not rows[-1]["passed"]):
                continue
            for trial in range(len(rows) + 1, 4):
                row = run_once(label, xy, trial)
                outcomes.append(row)
                atomic_json(REPORT, {"complete": False, "candidate_points": points, "outcomes": outcomes})
                print(f"{label} {xy} trial={trial} passed={row['passed']}", flush=True)
                if not row["passed"]:
                    break
        qualified = {
            f"outside_{i:02d}": len(rows := [r for r in outcomes if r["label"] == f"outside_{i:02d}"]) == 3
            and all(r["passed"] for r in rows)
            for i in range(1, len(points) + 1)
        }
        atomic_json(REPORT, {"complete": True, "candidate_points": points,
                            "qualified": qualified, "outcomes": outcomes})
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
