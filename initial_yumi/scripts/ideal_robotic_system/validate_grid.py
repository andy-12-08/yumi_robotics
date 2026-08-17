"""Run deliberate repeated Isaac trials at exact pickup-grid coordinates."""

import argparse
import json
import os
import time
from pathlib import Path

from pydantic import BaseModel

from .bridge_client import send
from .validate_consecutive import ExperimentSummary, wait_for_result


class GridCellResult(BaseModel):
    xy_m: tuple[float, float]
    trials: int
    passes: int
    qualified: bool
    experiments: list[ExperimentSummary]


class GridReport(BaseModel):
    repeats_per_cell: int
    cells: list[GridCellResult]
    passed: bool


def parse_values(text):
    return [float(value) for value in text.split(",")]


def write_override(path: Path, xy):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps({"forced_initial_cube_xy": xy}, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--project-root", type=Path, required=True)
    parser.add_argument("--x-values", required=True)
    parser.add_argument("--y-values", required=True)
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--run-timeout", type=float, default=120.0)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    root = args.project_root.resolve()
    scripts = root / "scripts" / "ideal_robotic_system"
    override_path = root / "ideal_robotic_system_experiment_config.json"
    result_path = root / "final_autonomous_pick_place_result.json"
    report_path = args.output.resolve() if args.output else root / "ideal_robotic_system_grid_validation.json"
    cells = []
    try:
        for x in parse_values(args.x_values):
            for y in parse_values(args.y_values):
                summaries = []
                for repetition in range(1, args.repeats + 1):
                    write_override(override_path, [x, y])
                    send(root, "run_file", scripts / "stop_timeline.py", timeout_s=10.0)
                    time.sleep(0.3)
                    send(root, "run_file", scripts / "run_isaac_experiment.py", timeout_s=30.0)
                    ready = json.loads((root / "final_autonomous_pick_place_ready.json").read_text(encoding="utf-8"))
                    if not ready.get("ready"):
                        raise RuntimeError(f"Grid point {(x, y)} rejected: {ready.get('message')}")
                    run_id = ready["run_id"]
                    send(root, "run_file", scripts / "start_timeline.py", timeout_s=10.0)
                    result = wait_for_result(result_path, run_id, args.run_timeout)
                    send(root, "run_file", scripts / "stop_timeline.py", timeout_s=10.0)
                    observations = result.get("observations") or []
                    sources = [item.get("observation", {}).get("source") for item in observations]
                    confidences = [item.get("observation", {}).get("confidence") for item in observations]
                    camera_valid = bool(observations) and all(
                        isinstance(source, str) and source.startswith("rgbd_pose_estimator")
                        for source in sources
                    ) and not (result.get("camera", {}).get("startup_errors") or [])
                    summary = ExperimentSummary(
                        sequence_number=repetition, run_id=run_id,
                        passed=bool(result.get("passed")) and camera_valid,
                        failure_reason=result.get("failure_reason"), attempts_used=int(result.get("attempts_used", 0)),
                        frames=int(result.get("frames", 0)), final_place_xy_error_m=result.get("final_place_xy_error_m"),
                        observation_count=len(result.get("observations") or []),
                        initial_cube_xy=list(result.get("initial_cube_xy") or []),
                        final_cube_center=list(result.get("final_cube_center") or []),
                        perception_source=sources[0] if sources else None,
                        minimum_perception_confidence=min(confidences) if confidences else None,
                        camera_startup_errors=len(result.get("camera", {}).get("startup_errors") or []),
                        camera_evidence_valid=camera_valid,
                    )
                    summaries.append(summary)
                    print(f"xy=({x:.4f},{y:.4f}) repeat={repetition} passed={summary.passed}", flush=True)
                passes = sum(item.passed for item in summaries)
                cells.append(GridCellResult(
                    xy_m=(x, y), trials=len(summaries), passes=passes,
                    qualified=passes == len(summaries), experiments=summaries,
                ))
                report = GridReport(repeats_per_cell=args.repeats, cells=cells, passed=all(c.qualified for c in cells))
                report_path.write_text(report.model_dump_json(indent=2), encoding="utf-8")
    finally:
        if override_path.exists():
            override_path.unlink()
    final = GridReport(repeats_per_cell=args.repeats, cells=cells, passed=all(c.qualified for c in cells))
    report_path.write_text(final.model_dump_json(indent=2), encoding="utf-8")
    if not final.passed:
        raise SystemExit("One or more pickup-grid cells failed qualification")


if __name__ == "__main__":
    main()
