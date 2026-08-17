"""Screen and confirm outward extensions of all four pickup corners in Isaac."""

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
REPORT = ROOT / "final_pickup_region_expansion_experiment.json"
STOP = SCRIPTS / "ideal_robotic_system" / "stop_timeline.py"
START = SCRIPTS / "ideal_robotic_system" / "start_timeline.py"
LOADER = SCRIPTS / "run_expanded_pickup_experiment.py"

# Radial outward directions from the current pickup-region centroid. Try 10 mm
# first; if it fails, make one conservative 5 mm attempt at that corner.
CANDIDATES = {
    "A_bottom_left": [(0.290, -0.220), (0.295, -0.215)],
    "B_bottom_right": [(0.390, -0.220), (0.385, -0.215)],
    "C_upper_right": [(0.390, -0.090), (0.385, -0.095)],
    "D_upper_left": [(0.290, -0.150), (0.295, -0.155)],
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
                "failure_reason": ready.get("message"), "camera_evidence_valid": False}
    run_id = ready["run_id"]
    send(ROOT, "run_file", START, timeout_s=10)
    result = wait_for_result(RESULT, run_id, 120)
    send(ROOT, "run_file", STOP, timeout_s=10)
    observations = result.get("observations") or []
    sources = [item.get("observation", {}).get("source") for item in observations]
    camera_valid = bool(observations) and all(
        isinstance(source, str) and source.startswith("rgbd_pose_estimator") for source in sources
    ) and not (result.get("camera", {}).get("startup_errors") or [])
    return {
        "label": label, "xy_m": list(xy), "trial": trial, "run_id": run_id,
        "passed": bool(result.get("passed")) and camera_valid,
        "controller_passed": bool(result.get("passed")),
        "camera_evidence_valid": camera_valid,
        "failure_reason": result.get("failure_reason"),
        "attempts_used": result.get("attempts_used"),
        "final_place_xy_error_m": result.get("final_place_xy_error_m"),
        "perceived_cube_centers": [item.get("observation", {}).get("position_m") for item in observations],
    }


def main():
    trials = []
    selected = {}
    try:
        for label, points in CANDIDATES.items():
            selected[label] = None
            for xy in points:
                screening = run_once(label, xy, 1)
                trials.append(screening)
                print(f"{label} xy={xy} screen passed={screening['passed']}", flush=True)
                atomic_json(REPORT, {"complete": False, "trials": trials, "selected": selected})
                if not screening["passed"]:
                    continue
                confirmations = [screening]
                for trial_number in (2, 3):
                    outcome = run_once(label, xy, trial_number)
                    trials.append(outcome)
                    confirmations.append(outcome)
                    print(f"{label} xy={xy} confirm={trial_number} passed={outcome['passed']}", flush=True)
                    atomic_json(REPORT, {"complete": False, "trials": trials, "selected": selected})
                    if not outcome["passed"]:
                        break
                if all(item["passed"] for item in confirmations) and len(confirmations) == 3:
                    selected[label] = list(xy)
                    break
        passed = all(value is not None for value in selected.values())
        atomic_json(REPORT, {"complete": True, "passed": passed, "trials": trials, "selected": selected})
        print(json.dumps({"passed": passed, "selected": selected}, indent=2))
    finally:
        if OVERRIDE.exists():
            OVERRIDE.unlink()
        try:
            send(ROOT, "run_file", STOP, timeout_s=10)
        except Exception:
            pass


if __name__ == "__main__":
    main()
