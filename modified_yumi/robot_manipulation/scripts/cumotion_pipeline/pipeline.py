"""Orchestrate a fixed-endpoint multi-mode manipulation plan."""

import json
from pathlib import Path
import numpy as np

from .assets import RobotAssetFactory
from .backend import CumotionBackend, joint_length
from .models import Phase, SegmentResult
from .world import PlanningWorldFactory


def minimum_jerk_segment(name, mode, start_deg, goal_deg, count=121):
    start, goal = np.asarray(start_deg, float), np.asarray(goal_deg, float)
    samples = []
    for index in range(count):
        t = index / (count - 1)
        blend = 10 * t**3 - 15 * t**4 + 6 * t**5
        samples.append((start + blend * (goal - start)).tolist())
    return SegmentResult(
        name, mode, "fixed_endpoint_minimum_jerk", samples, 2, 0.0,
        joint_length(np.radians(samples)), 0,
    )


class PhasedCumotionPipeline:
    def __init__(self, repository: Path, project: Path, stage, task_config, settings: dict):
        self.repository = repository
        self.project = project
        self.stage = stage
        self.task_config = task_config
        self.settings = settings
        self.phases = [Phase(**row) for row in settings["phases"]]
        self.assets = RobotAssetFactory(repository, project / ".runtime", settings)
        self.world = PlanningWorldFactory(stage, task_config, settings)
        self.backends = {}

    def _backend(self, mode):
        if mode not in self.backends:
            world = self.world
            if not self.settings.get("include_obstacle_groups"):
                class EmptyPlanningWorld:
                    @staticmethod
                    def populate(interface):
                        return []
                world = EmptyPlanningWorld()
            self.backends[mode] = CumotionBackend(
                self.assets.build(mode), world, self.settings
            )
        return self.backends[mode]

    def run(self) -> dict:
        poses = self.settings["fixed_poses_deg"]
        selected, explored = [], {}
        for phase in self.phases:
            (self.project / ".runtime/cumotion_phase_status.json").write_text(
                json.dumps({"phase": phase.name, "state": "planning"}, indent=2)
            )
            start, goal = poses[phase.start], poses[phase.goal]
            if phase.planner == "cumotion":
                result, candidates = self._backend(phase.mode).plan(
                    phase.name, phase.mode, start, goal
                )
                explored[phase.name] = [candidate.to_dict() for candidate in candidates]
            else:
                result = minimum_jerk_segment(phase.name, phase.mode, start, goal)
                explored[phase.name] = [result.to_dict()]
            selected.append(result)
            (self.project / ".runtime/cumotion_phase_status.json").write_text(
                json.dumps({"phase": phase.name, "state": "complete"}, indent=2)
            )

        numerical_tolerance_deg = 1.0e-4
        continuity = all(
            np.max(np.abs(np.asarray(selected[i].samples_deg[-1]) - np.asarray(selected[i + 1].samples_deg[0]))) < numerical_tolerance_deg
            for i in range(len(selected) - 1)
        )
        endpoint_error = max(
            float(np.max(np.abs(np.asarray(row.samples_deg[-1]) - np.asarray(poses[phase.goal]))))
            for row, phase in zip(selected, self.phases)
        )
        return {
            "passed": bool(continuity and endpoint_error < numerical_tolerance_deg),
            "planner": "Isaac Sim 6 cuMotion GraphBasedMotionPlanner + TrajectoryOptimizer",
            "fixed_endpoints": ["home", "grasp", "lowered_drop", "home"],
            "global_optimality_claim": False,
            "selection_rule": "minimum joint-space arc length, duration as tie-breaker",
            "attempts_per_cumotion_segment": self.settings["attempts_per_segment"],
            "continuity_passed": continuity,
            "maximum_endpoint_error_deg": endpoint_error,
            "total_joint_length_rad": sum(row.joint_length_rad for row in selected),
            "obstacles": self._backend("empty").obstacles,
            "loaded_collision_geometry": self.settings["loaded_chip_spheres"],
            "selected_segments": [row.to_dict() for row in selected],
            "explored_candidates": explored,
        }
