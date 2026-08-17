"""Run three physical trials of the smallest feasible tilted case-1 grasp."""
import json, os, time
from pathlib import Path
from ideal_robotic_system.bridge_client import send
from ideal_robotic_system.validate_consecutive import wait_for_result

ROOT = Path(__file__).resolve().parents[1]
OVERRIDE = ROOT / "ideal_robotic_system_experiment_config.json"
RESULT = ROOT / "final_autonomous_pick_place_result.json"
READY = ROOT / "final_autonomous_pick_place_ready.json"
REPORT = ROOT / "tilted_case1_physical_validation.json"
STOP = ROOT / "scripts/ideal_robotic_system/stop_timeline.py"
START = ROOT / "scripts/ideal_robotic_system/start_timeline.py"
LOADER = ROOT / "scripts/run_tilted_case1_experiment.py"

def atomic(path, value):
    tmp = path.with_suffix(path.suffix + ".tmp"); tmp.write_text(json.dumps(value, indent=2), encoding="utf-8"); os.replace(tmp, path)

def main():
    outcomes = []
    try:
        for trial in (1, 2, 3):
            atomic(OVERRIDE, {"forced_initial_cube_xy": [0.290, -0.250]})
            send(ROOT, "run_file", STOP, timeout_s=10); time.sleep(0.3)
            loaded = send(ROOT, "run_file", LOADER, timeout_s=30)
            if not loaded.get("ok"): raise RuntimeError(loaded)
            ready = json.loads(READY.read_text(encoding="utf-8")); run_id = ready["run_id"]
            send(ROOT, "run_file", START, timeout_s=10)
            result = wait_for_result(RESULT, run_id, 150)
            send(ROOT, "run_file", STOP, timeout_s=10)
            item = {"trial": trial, "passed": bool(result.get("passed")),
                    "attempts_used": result.get("attempts_used"),
                    "failure_reason": result.get("failure_reason"),
                    "final_place_xy_error_m": result.get("final_place_xy_error_m")}
            outcomes.append(item); atomic(REPORT, {"complete": False, "outcomes": outcomes})
            print(f"trial={trial} passed={item['passed']} reason={item['failure_reason']}", flush=True)
            if not item["passed"]: break
        atomic(REPORT, {"complete": True, "qualified_3_of_3": len(outcomes)==3 and all(x["passed"] for x in outcomes), "outcomes": outcomes})
    finally:
        if OVERRIDE.exists(): OVERRIDE.unlink()
        try: send(ROOT, "run_file", STOP, timeout_s=10)
        except Exception: pass

if __name__ == "__main__": main()
