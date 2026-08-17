"""Host-side gated validation against a running Isaac file bridge."""

import argparse
import json
import time
from pathlib import Path
from typing import List, Optional

from pydantic import BaseModel

from .bridge_client import send


class ExperimentSummary(BaseModel):
    sequence_number: int
    run_id: str
    passed: bool
    failure_reason: Optional[str] = None
    attempts_used: int
    frames: int
    final_place_xy_error_m: Optional[float] = None
    observation_count: int
    initial_cube_xy: List[float]
    final_cube_center: List[float]
    perception_source: Optional[str] = None
    minimum_perception_confidence: Optional[float] = None
    camera_startup_errors: int = 0
    camera_evidence_valid: bool = False


class ValidationReport(BaseModel):
    required_consecutive_passes: int
    achieved_consecutive_passes: int
    total_experiments: int
    passed: bool
    experiments: List[ExperimentSummary]
    infrastructure_restarts: int = 0


def wait_for_result(result_path: Path, run_id: str, timeout_s: float):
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--project-root", type=Path, required=True)
    parser.add_argument("--required", type=int, default=5)
    parser.add_argument("--maximum-runs", type=int, default=15)
    parser.add_argument("--run-timeout", type=float, default=60.0)
    parser.add_argument("--maximum-infrastructure-restarts", type=int, default=5)
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()

    root = args.project_root.resolve()
    scripts = root / "scripts" / "ideal_robotic_system"
    ready_path = root / "final_autonomous_pick_place_ready.json"
    result_path = root / "final_autonomous_pick_place_result.json"
    report_path = root / "ideal_robotic_system_validation.json"
    summaries = []
    consecutive = 0
    infrastructure_restarts = 0
    if args.resume and report_path.exists():
        previous = ValidationReport.model_validate_json(report_path.read_text(encoding="utf-8"))
        summaries = list(previous.experiments)
        infrastructure_restarts = previous.infrastructure_restarts
        for summary in reversed(summaries):
            if not summary.passed:
                break
            consecutive += 1
        print(
            f"resuming completed={len(summaries)} streak={consecutive}/{args.required} "
            f"infrastructure_restarts={infrastructure_restarts}",
            flush=True,
        )

    while len(summaries) < args.maximum_runs:
        sequence_number = len(summaries) + 1
        send(root, "run_file", scripts / "stop_timeline.py", timeout_s=10.0)
        time.sleep(0.5)
        loaded = send(root, "run_file", scripts / "run_isaac_experiment.py", timeout_s=30.0)
        if not loaded.get("ok"):
            raise RuntimeError(f"Experiment failed to load: {loaded}")
        ready = json.loads(ready_path.read_text(encoding="utf-8"))
        run_id = ready["run_id"]
        time.sleep(0.5)
        send(root, "run_file", scripts / "start_timeline.py", timeout_s=10.0)
        try:
            result = wait_for_result(result_path, run_id, args.run_timeout)
        except TimeoutError as exc:
            infrastructure_restarts += 1
            print(
                f"infrastructure_timeout run_id={run_id} restart="
                f"{infrastructure_restarts}/{args.maximum_infrastructure_restarts}",
                flush=True,
            )
            try:
                send(root, "run_file", scripts / "stop_timeline.py", timeout_s=10.0)
            except Exception:
                pass
            if infrastructure_restarts > args.maximum_infrastructure_restarts:
                raise exc
            continue
        send(root, "run_file", scripts / "stop_timeline.py", timeout_s=10.0)
        observations = result.get("observations") or []
        sources = [item.get("observation", {}).get("source") for item in observations]
        confidences = [item.get("observation", {}).get("confidence") for item in observations]
        camera_evidence_valid = bool(observations) and all(
            isinstance(source, str) and source.startswith("rgbd_pose_estimator") for source in sources
        ) and not (result.get("camera", {}).get("startup_errors") or [])
        summary = ExperimentSummary(
            sequence_number=sequence_number,
            run_id=run_id,
            passed=bool(result.get("passed")),
            failure_reason=result.get("failure_reason"),
            attempts_used=int(result.get("attempts_used", 0)),
            frames=int(result.get("frames", 0)),
            final_place_xy_error_m=result.get("final_place_xy_error_m"),
            observation_count=len(result.get("observations") or []),
            initial_cube_xy=list(result.get("initial_cube_xy") or []),
            final_cube_center=list(result.get("final_cube_center") or []),
            perception_source=sources[0] if sources else None,
            minimum_perception_confidence=min(confidences) if confidences else None,
            camera_startup_errors=len(result.get("camera", {}).get("startup_errors") or []),
            camera_evidence_valid=camera_evidence_valid,
        )
        summary.passed = bool(summary.passed and camera_evidence_valid)
        summaries.append(summary)
        consecutive = consecutive + 1 if summary.passed else 0
        report = ValidationReport(
            required_consecutive_passes=args.required,
            achieved_consecutive_passes=consecutive,
            total_experiments=len(summaries),
            passed=consecutive >= args.required,
            experiments=summaries,
            infrastructure_restarts=infrastructure_restarts,
        )
        report_path.write_text(report.model_dump_json(indent=2), encoding="utf-8")
        print(
            f"run={sequence_number} id={run_id} passed={summary.passed} "
            f"attempts={summary.attempts_used} error_m={summary.final_place_xy_error_m} "
            f"streak={consecutive}/{args.required}",
            flush=True,
        )
        if consecutive >= args.required:
            return
    raise SystemExit(f"Did not achieve {args.required} consecutive passes in {args.maximum_runs} runs")


if __name__ == "__main__":
    main()
