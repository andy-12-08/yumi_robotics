"""Run controlled camera-driven robustness scenarios in a live Isaac stage."""

import json
import os
import time
from pathlib import Path

from pydantic import BaseModel

from .bridge_client import send
from .validate_consecutive import wait_for_result


class ScenarioResult(BaseModel):
    name: str
    conditions: dict
    expected_task_pass: bool
    observed_task_pass: bool
    qualified: bool
    failure_reason: str | None = None
    perception_source: str | None = None
    confidence: float | None = None
    placement_error_m: float | None = None


class RobustnessReport(BaseModel):
    scenarios: list[ScenarioResult]
    passed: bool


SCENARIOS = (
    ("nominal_blue", {"forced_initial_cube_xy": [0.3334, -0.1892]}, True),
    ("red_object", {"forced_initial_cube_xy": [0.3334, -0.1892], "cube_color_rgb": [1.0, 0.05, 0.05]}, True),
    ("green_object", {"forced_initial_cube_xy": [0.3334, -0.1892], "cube_color_rgb": [0.05, 0.9, 0.10]}, True),
    ("heavy_payload", {"forced_initial_cube_xy": [0.3334, -0.1892], "cube_mass_kg": 0.070}, True),
    ("reduced_friction", {"forced_initial_cube_xy": [0.3334, -0.1892], "static_friction": 0.7, "dynamic_friction": 0.5}, True),
    ("qualified_edge", {"forced_initial_cube_xy": [0.3340, -0.1885]}, True),
    # Achromatic target is deliberately rejected by the saturation gate. This
    # represents loss of usable visual contrast and must stop before motion.
    ("low_contrast_fail_closed", {"forced_initial_cube_xy": [0.3334, -0.1892], "cube_color_rgb": [0.35, 0.35, 0.35]}, False),
)


def write_config(path, payload):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def main():
    root = Path(__file__).resolve().parents[2]
    scripts = root / "scripts" / "ideal_robotic_system"
    config_path = root / "ideal_robotic_system_experiment_config.json"
    result_path = root / "final_autonomous_pick_place_result.json"
    output_path = root / "ideal_robotic_system_rgbd_robustness.json"
    results = []
    try:
        for name, conditions, expected_pass in SCENARIOS:
            write_config(config_path, conditions)
            send(root, "run_file", scripts / "stop_timeline.py", timeout_s=10.0)
            time.sleep(0.3)
            send(root, "run_file", scripts / "run_isaac_experiment.py", timeout_s=30.0)
            ready = json.loads((root / "final_autonomous_pick_place_ready.json").read_text(encoding="utf-8"))
            run_id = ready["run_id"]
            send(root, "run_file", scripts / "start_timeline.py", timeout_s=10.0)
            result = wait_for_result(result_path, run_id, 120.0)
            send(root, "run_file", scripts / "stop_timeline.py", timeout_s=10.0)
            observations = result.get("observations") or []
            observation = observations[0].get("observation", {}) if observations else {}
            observed_pass = bool(result.get("passed"))
            camera_provenance = (
                not expected_pass
                or str(observation.get("source", "")).startswith("rgbd_pose_estimator")
            )
            qualified = observed_pass == expected_pass and camera_provenance
            item = ScenarioResult(
                name=name, conditions=conditions, expected_task_pass=expected_pass,
                observed_task_pass=observed_pass, qualified=qualified,
                failure_reason=result.get("failure_reason"),
                perception_source=observation.get("source"), confidence=observation.get("confidence"),
                placement_error_m=result.get("final_place_xy_error_m"),
            )
            results.append(item)
            report = RobustnessReport(scenarios=results, passed=all(value.qualified for value in results))
            output_path.write_text(report.model_dump_json(indent=2), encoding="utf-8")
            print(f"scenario={name} observed_pass={observed_pass} qualified={qualified}", flush=True)
    finally:
        if config_path.exists():
            config_path.unlink()
    report = RobustnessReport(scenarios=results, passed=len(results) == len(SCENARIOS) and all(v.qualified for v in results))
    output_path.write_text(report.model_dump_json(indent=2), encoding="utf-8")
    if not report.passed:
        raise SystemExit("One or more robustness scenarios failed")


if __name__ == "__main__":
    main()
