"""Physical RGB-D validation of the outermost exact-IK frontier quadrilateral."""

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
REPORT = ROOT / "dense_5mm_new_extremes_repeated_validation.json"
STOP = SCRIPTS / "ideal_robotic_system" / "stop_timeline.py"
START = SCRIPTS / "ideal_robotic_system" / "start_timeline.py"
LOADER = SCRIPTS / "run_expanded_pickup_experiment.py"
CANDIDATES = {
    "bottom_left_final": (0.330, -0.280),
    "bottom_right_final": (0.360, -0.280),
    "lower_right_final": (0.415, -0.230),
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
    perceived = observations[-1].get("observation", {}).get("position_m") if observations else None
    perception_error = (
        ((perceived[0] - xy[0]) ** 2 + (perceived[1] - xy[1]) ** 2) ** 0.5
        if perceived else float("inf")
    )
    # Isolated incomplete startup frames are harmless once a calibrated RGB-D
    # estimate is accepted.  Validate the estimate itself against ground truth.
    camera_valid = bool(observations) and all(
        isinstance(source, str) and source.startswith("rgbd_pose_estimator") for source in sources
    ) and perception_error <= 0.010
    return {
        "label": label, "xy_m": list(xy), "trial": trial, "run_id": run_id,
        "passed": bool(result.get("passed")) and camera_valid,
        "controller_passed": bool(result.get("passed")), "camera_evidence_valid": camera_valid,
        "perceived_xy_m": perceived[:2] if perceived else None,
        "failure_reason": result.get("failure_reason"), "attempts_used": result.get("attempts_used"),
        "final_place_xy_error_m": result.get("final_place_xy_error_m"),
    }


def main():
    outcomes = []
    try:
        for label, xy in CANDIDATES.items():
            first = run_once(label, xy, 1)
            outcomes.append(first)
            print(f"{label} screen passed={first['passed']} perceived={first.get('perceived_xy_m')}", flush=True)
            atomic_json(REPORT, {"complete": False, "outcomes": outcomes})
            if first["passed"]:
                for trial in (2, 3):
                    result = run_once(label, xy, trial)
                    outcomes.append(result)
                    print(f"{label} confirm={trial} passed={result['passed']}", flush=True)
                    atomic_json(REPORT, {"complete": False, "outcomes": outcomes})
                    if not result["passed"]:
                        break
        qualified = {
            label: all(item["passed"] for item in outcomes if item["label"] == label)
                and len([item for item in outcomes if item["label"] == label]) == 3
            for label in CANDIDATES
        }
        atomic_json(REPORT, {"complete": True, "qualified": qualified, "outcomes": outcomes})
        print(json.dumps(qualified, indent=2))
    finally:
        if OVERRIDE.exists():
            OVERRIDE.unlink()
        try:
            send(ROOT, "run_file", STOP, timeout_s=10)
        except Exception:
            pass


if __name__ == "__main__":
    main()
