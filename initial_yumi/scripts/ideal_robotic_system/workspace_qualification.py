"""Aggregate randomized experiments into explicit pickup-workspace cells."""

import argparse
import json
import math
from pathlib import Path

from pydantic import BaseModel, Field


class WorkspaceCell(BaseModel):
    x_index: int
    y_index: int
    x_range_m: tuple[float, float]
    y_range_m: tuple[float, float]
    trials: int
    passes: int
    success_rate: float
    qualified: bool


class WorkspaceQualification(BaseModel):
    cell_size_m: float
    minimum_trials_per_cell: int
    minimum_success_rate: float
    cells: list[WorkspaceCell]


def qualify(experiments, cell_size_m=0.001, minimum_trials_per_cell=5, minimum_success_rate=0.95):
    if cell_size_m <= 0.0:
        raise ValueError("cell_size_m must be positive")
    buckets = {}
    for experiment in experiments:
        xy = experiment.get("initial_cube_xy") or []
        if len(xy) != 2:
            continue
        index = (math.floor(float(xy[0]) / cell_size_m), math.floor(float(xy[1]) / cell_size_m))
        bucket = buckets.setdefault(index, [0, 0])
        bucket[0] += 1
        bucket[1] += int(bool(experiment.get("passed")))
    cells = []
    for (x_index, y_index), (trials, passes) in sorted(buckets.items()):
        rate = passes / trials
        cells.append(
            WorkspaceCell(
                x_index=x_index, y_index=y_index,
                x_range_m=(x_index * cell_size_m, (x_index + 1) * cell_size_m),
                y_range_m=(y_index * cell_size_m, (y_index + 1) * cell_size_m),
                trials=trials, passes=passes, success_rate=rate,
                qualified=trials >= minimum_trials_per_cell and rate >= minimum_success_rate,
            )
        )
    return WorkspaceQualification(
        cell_size_m=cell_size_m,
        minimum_trials_per_cell=minimum_trials_per_cell,
        minimum_success_rate=minimum_success_rate,
        cells=cells,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cell-size", type=float, default=0.001)
    parser.add_argument("--minimum-trials", type=int, default=5)
    parser.add_argument("--minimum-success-rate", type=float, default=0.95)
    args = parser.parse_args()
    report = json.loads(args.report.read_text(encoding="utf-8"))
    result = qualify(report.get("experiments", []), args.cell_size, args.minimum_trials, args.minimum_success_rate)
    args.output.write_text(result.model_dump_json(indent=2), encoding="utf-8")
    print(f"cells={len(result.cells)} qualified={sum(cell.qualified for cell in result.cells)}")


if __name__ == "__main__":
    main()
