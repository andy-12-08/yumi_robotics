"""Reusable cuMotion free-space planning for Isaac Sim robots."""

import math
from pathlib import Path
from typing import Any, Callable, Sequence

from isaacsim.robot_motion.cumotion import (
    CumotionWorldInterface, GraphBasedMotionPlanner, load_cumotion_robot,
)
from pydantic import BaseModel, ConfigDict, Field

from pick_place.isaac.ik import LulaIkPlanner
from pick_place.kinematics import deg_to_rad, max_abs_joint_delta, rad_to_deg
from pick_place.runtime_state import RuntimeState


class CumotionConfig(BaseModel):
    """Immutable cuMotion robot, tool, and trajectory settings."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    arm_name: str = Field(min_length=1)
    active_suffix: str = Field(pattern=r"^[lr]$")
    asset_directory: Path
    tcp_frame: str = Field(min_length=1)
    active_joint_names: tuple[str, ...]
    inactive_joint_names: tuple[str, ...]
    ready_pose_deg: tuple[float, ...]
    maximum_velocity_rad_s: float = Field(gt=0.0)
    maximum_acceleration_rad_s2: float = Field(gt=0.0)
    cache_version: str = Field(min_length=1)


class CumotionPlanner:
    """Own cuMotion assets, cached resources, planning, and diagnostics."""

    def __init__(self, config: CumotionConfig, ik_planner: LulaIkPlanner, runtime: RuntimeState) -> None:
        """Initialize the planner.

        Args:
            config: Validated cuMotion settings.
            ik_planner: Planner that owns the generated TCP URDF.
            runtime: Process-local Isaac resource cache.
        """
        self.config = config
        self.ik_planner = ik_planner
        self.runtime = runtime
        self.robot: Any = None
        self.world: Any = None
        self.planner: Any = None
        self.diagnostics: dict[str, Any] = {"initialized": False, "planned_segments": []}

    def _xrdf_text(self) -> str:
        """Render the cuMotion XRDF for the selected YuMi arm.

        Returns:
            Complete XRDF text containing active joints, default configuration,
            collision geometry, self-collision exclusions, and tool frame data.
        """
        defaults = dict(zip(self.config.active_joint_names, deg_to_rad(self.config.ready_pose_deg)))
        lines = [f"  {name}: {value:.10f}" for name, value in defaults.items()]
        lines.extend(f"  {name}: 0.0" for name in self.config.inactive_joint_names)
        lines.extend(("  gripper_r_joint: 0.025", "  gripper_l_joint: 0.025"))
        joints = "\n".join(f'    - "{name}"' for name in self.config.active_joint_names)
        suffix = self.config.active_suffix
        arm = self.config.arm_name
        return f'''format: xrdf
format_version: 2.0

default_joint_positions:
{chr(10).join(lines)}

cspace:
  joint_names:
{joints}
  acceleration_limits: [4.0, 4.0, 5.0, 5.0, 6.0, 6.0, 6.0]
  jerk_limits: [400.0, 400.0, 500.0, 500.0, 600.0, 600.0, 600.0]

tool_frames: ["{self.config.tcp_frame}"]

world_collision:
  geometry: "yumi_{arm}_arm_spheres"

geometry:
  yumi_{arm}_arm_spheres:
    spheres:
      yumi_link_1_{suffix}:
        - center: [0.0, 0.0, 0.05]
          radius: 0.035
      yumi_link_3_{suffix}:
        - center: [0.0, 0.0, 0.04]
          radius: 0.035
      yumi_link_5_{suffix}:
        - center: [0.0, 0.0, 0.03]
          radius: 0.030
      yumi_link_7_{suffix}:
        - center: [0.0, 0.0, 0.02]
          radius: 0.025
      gripper_{suffix}_base:
        - center: [0.0, 0.0, 0.015]
          radius: 0.022
        - center: [0.0, 0.0, 0.045]
          radius: 0.018
        - center: [0.0, 0.0, 0.075]
          radius: 0.018
        - center: [0.0, 0.0, 0.105]
          radius: 0.017
        - center: [0.0, 0.0, 0.130]
          radius: 0.012
'''

    def write_assets(self) -> tuple[Path, Path]:
        """Write the robot URDF and XRDF used by cuMotion.

        Returns:
            Paths to the generated URDF and XRDF.
        """
        _, tcp_urdf = self.ik_planner.ensure_assets()
        self.config.asset_directory.mkdir(parents=True, exist_ok=True)
        urdf = self.config.asset_directory / "robot.urdf"
        xrdf = self.config.asset_directory / "robot.xrdf"
        urdf.write_text(tcp_urdf.read_text(encoding="utf-8"), encoding="utf-8")
        xrdf.write_text(self._xrdf_text(), encoding="utf-8")
        return urdf, xrdf

    def ensure(self, stage: Any) -> None:
        """Initialize or restore cached cuMotion resources.

        Args:
            stage: Active USD stage used as the cache identity.
        """
        if self.planner is not None:
            return
        cache_key = f"{self.config.arm_name}:{self.config.cache_version}"
        cached = self.runtime.cumotion_resources.get(cache_key)
        reused = cached is not None and cached.get("stage") is stage
        if reused:
            self.robot, self.world, self.planner = cached["robot"], cached["world"], cached["planner"]
        else:
            self.write_assets()
            self.robot = load_cumotion_robot(self.config.asset_directory)
            self.world = CumotionWorldInterface(visualize_debug_prims=False)
            self.planner = GraphBasedMotionPlanner(
                cumotion_robot=self.robot,
                cumotion_world_interface=self.world,
                tool_frame=self.config.tcp_frame,
            )
            self.runtime.cumotion_resources[cache_key] = {
                "stage": stage, "robot": self.robot, "world": self.world, "planner": self.planner,
            }
        self.diagnostics.update({
            "initialized": True,
            "reused": reused,
            "extension": "isaacsim.robot_motion.cumotion",
            "algorithm": "GraphBasedMotionPlanner",
            "controlled_joints": list(self.robot.controlled_joint_names),
            "xrdf": str(self.config.asset_directory / "robot.xrdf"),
            "contact_strategy": "constrained contact phases with cuMotion free-space motion",
        })

    def plan_segment(
        self,
        stage: Any,
        name: str,
        start_deg: Sequence[float],
        goal_deg: Sequence[float],
        control_period_s: float,
        collision_validator: Callable[[str, list[list[float]]], Any],
    ) -> list[list[float]]:
        """Plan, sample, and collision-check one joint-space segment.

        Args:
            stage: Active USD stage.
            name: Diagnostic segment name.
            start_deg: Starting joint pose in degrees.
            goal_deg: Goal joint pose in degrees.
            control_period_s: Controller sample period in seconds.
            collision_validator: Callback for full-link path validation.

        Returns:
            Sampled joint trajectory in degrees.
        """
        self.ensure(stage)
        if max_abs_joint_delta(start_deg, goal_deg) <= 1e-6:
            samples = [list(goal_deg)]
            self.diagnostics["planned_segments"].append({"name": name, "waypoint_count": 1, "sample_count": 1, "duration_s": 0.0, "status": "already_at_goal"})
            return samples
        path = self.planner.plan_to_cspace_target(deg_to_rad(start_deg), deg_to_rad(goal_deg))
        if path is None:
            raise RuntimeError(f"cuMotion failed to plan {name}")
        waypoint_count = path.get_waypoints_count()
        trajectory = path.to_minimal_time_joint_trajectory(
            max_velocities=[self.config.maximum_velocity_rad_s] * 7,
            max_accelerations=[self.config.maximum_acceleration_rad_s2] * 7,
            robot_joint_space=list(self.robot.controlled_joint_names),
            active_joints=list(self.robot.controlled_joint_names),
        )
        count = max(24, waypoint_count * 8, int(math.ceil(float(trajectory.duration) / control_period_s)) + 1)
        samples = [
            rad_to_deg(trajectory.get_target_state(trajectory.duration * index / float(count - 1)).joints.positions.numpy().flatten())
            for index in range(count)
        ]
        report = collision_validator(name, samples)
        if not report.allowed:
            raise RuntimeError(f"cuMotion path collision: {report.link_a}, {report.link_b_or_obstacle}")
        self.diagnostics["planned_segments"].append({"name": name, "waypoint_count": waypoint_count, "sample_count": count, "duration_s": trajectory.duration})
        return samples
