"""cuMotion graph search, trajectory optimization, and sampling backend."""

import math
import numpy as np
import cumotion
from isaacsim.robot_motion.cumotion import (
    CumotionWorldInterface,
    GraphBasedMotionPlanner,
    TrajectoryOptimizer,
    load_cumotion_robot,
)

from .models import SegmentResult


def joint_length(samples_rad) -> float:
    points = np.asarray(samples_rad, float)
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum()) if len(points) > 1 else 0.0


def sample_trajectory(trajectory, period_s: float) -> list[list[float]]:
    count = max(2, int(math.ceil(float(trajectory.duration) / period_s)) + 1)
    rows = []
    for index in range(count):
        state = trajectory.get_target_state(float(trajectory.duration) * index / (count - 1))
        rows.append(np.degrees(state.joints.positions.numpy().reshape(-1)).tolist())
    return rows


class CumotionBackend:
    def __init__(self, asset_dir, world_factory, settings):
        self.settings = settings
        self.robot = load_cumotion_robot(asset_dir)
        base_transform = (
            world_factory.world_to_robot_base()
            if hasattr(world_factory, "world_to_robot_base")
            else None
        )
        self.world = CumotionWorldInterface(
            world_to_robot_base=base_transform, visualize_debug_prims=False
        )
        self.obstacles = world_factory.populate(self.world)
        self.graph = GraphBasedMotionPlanner(
            cumotion_robot=self.robot,
            cumotion_world_interface=self.world,
            tool_frame=settings.get("tool_frame", "gripper_l_tcp"),
        )
        self.graph.get_graph_planner_config().set_param(
            "max_iterations",
            cumotion.MotionPlannerConfig.ParamValue(int(settings.get("max_graph_iterations", 5000))),
        )
        self.optimizer = None
        # Force cuMotion's lazy CUDA/graph initialization with a trivial valid
        # query before evaluating task endpoints.  The first nontrivial query
        # can otherwise return None while kernels are being materialized.
        default = np.asarray(self.robot.robot_description.default_cspace_configuration(), float)
        self.graph.plan_to_cspace_target(
            default, default + np.asarray([1.0e-3, 0, 0, 0, 0, 0, 0], float)
        )

    def _from_path(self, name, mode, path, attempt):
        raw = np.asarray(path.get_waypoints().numpy(), float)
        timed = path.to_minimal_time_joint_trajectory(
            max_velocities=[self.settings["maximum_velocity_rad_s"]] * 7,
            max_accelerations=[self.settings["maximum_acceleration_rad_s2"]] * 7,
            robot_joint_space=list(self.robot.controlled_joint_names),
            active_joints=list(self.robot.controlled_joint_names),
        )
        return SegmentResult(
            name, mode, "GraphBasedMotionPlanner", sample_trajectory(timed, self.settings["control_period_s"]),
            int(path.get_waypoints_count()), float(timed.duration), joint_length(raw), attempt,
        )

    def _from_optimizer(self, name, mode, start, goal, attempt):
        if self.optimizer is None:
            self.optimizer = TrajectoryOptimizer(
                cumotion_robot=self.robot,
                robot_joint_space=list(self.robot.controlled_joint_names),
                cumotion_world_interface=self.world,
                tool_frame=self.settings.get("tool_frame", "gripper_l_tcp"),
            )
        target = cumotion.TrajectoryOptimizer.CSpaceTarget(
            goal,
            translation_path_constraint=cumotion.TrajectoryOptimizer.CSpaceTarget.TranslationPathConstraint.none(),
            orientation_path_constraint=cumotion.TrajectoryOptimizer.CSpaceTarget.OrientationPathConstraint.none(),
        )
        trajectory = self.optimizer.plan_to_goal(start, target)
        if trajectory is None:
            return None
        samples = sample_trajectory(trajectory, self.settings["control_period_s"])
        return SegmentResult(
            name, mode, "TrajectoryOptimizer", samples, len(samples), float(trajectory.duration),
            joint_length(np.radians(samples)), attempt,
        )

    def plan(self, name, mode, start_deg, goal_deg):
        start, goal = np.radians(start_deg), np.radians(goal_deg)
        candidates = []
        # Try the deterministic optimizer first.  It collision-checks against
        # the same cuMotion world and normally returns the shortest smooth
        # direct homotopy in a fraction of the graph-search time.
        optimized = self._from_optimizer(name, mode, start, goal, 0)
        if optimized is not None:
            candidates.append(optimized)
        # Invoke stochastic graph search only when the direct optimized route
        # is blocked.  Repeating both solvers for every already-clear segment
        # froze Isaac's UI without improving the selected path.
        if not candidates:
            for attempt in range(int(self.settings["attempts_per_segment"])):
                path = self.graph.plan_to_cspace_target(start, goal)
                if path is not None:
                    candidates.append(self._from_path(name, mode, path, attempt))
                    break
        if not candidates:
            raise RuntimeError(f"cuMotion found no path for {name}")
        # cuMotion samples are float32; restore the contractually fixed phase
        # endpoints exactly so adjacent manipulation modes are continuous.
        for candidate in candidates:
            candidate.samples_deg[0] = [float(value) for value in start_deg]
            candidate.samples_deg[-1] = [float(value) for value in goal_deg]
        candidates.sort(key=lambda item: (item.joint_length_rad, item.duration_s))
        return candidates[0], candidates
