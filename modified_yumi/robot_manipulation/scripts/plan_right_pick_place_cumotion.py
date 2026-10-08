"""Generate the complete pre-motion right-arm plan in the live Isaac stage."""

import importlib
import json
from pathlib import Path
import sys
import numpy as np

SCRIPTS = Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path: sys.path.insert(0, str(SCRIPTS))
importlib.invalidate_caches()
for module_name in tuple(sys.modules):
    if module_name == "cumotion_pipeline" or module_name.startswith("cumotion_pipeline."):
        del sys.modules[module_name]

from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline import PhasedCumotionPipeline
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory
from isaacsim.robot_motion.cumotion import CumotionWorldInterface, GraphBasedMotionPlanner, load_cumotion_robot

PROJECT = Path(__file__).resolve().parents[1]
REPOSITORY = PROJECT.parents[1]
settings = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
task_config = load_config(PROJECT / "config/bimanual_pick_place.json")
tool_frame = settings["tool_frame"]

prime_assets = RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", settings).build("empty")
prime_robot = load_cumotion_robot(prime_assets)
prime_planner = GraphBasedMotionPlanner(prime_robot, CumotionWorldInterface(), tool_frame=tool_frame)
prime_default = np.asarray(prime_robot.robot_description.default_cspace_configuration(), float)
poses = settings["fixed_poses_deg"]
prime_planner.plan_to_cspace_target(prime_default, np.radians(poses["home_clear"]))
prime_planner.plan_to_cspace_target(np.radians(poses["home_clear"]), np.radians(poses["approach_clear"]))

loaded_assets = RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", settings).build("loaded")
loaded_robot = load_cumotion_robot(loaded_assets)
loaded_planner = GraphBasedMotionPlanner(loaded_robot, CumotionWorldInterface(), tool_frame=tool_frame)
loaded_planner.plan_to_cspace_target(np.asarray(loaded_robot.robot_description.default_cspace_configuration(), float), np.radians(poses["transport_clear"]))
loaded_planner.plan_to_cspace_target(np.radians(poses["transport_clear"]), np.radians(poses["carry"]))

pipeline = PhasedCumotionPipeline(REPOSITORY, PROJECT, active_stage(), task_config, settings)
world = PlanningWorldFactory(active_stage(), task_config, settings)
pipeline.backends["empty"] = CumotionBackend(prime_assets, world, settings)
pipeline.backends["loaded"] = CumotionBackend(loaded_assets, world, settings)
result = pipeline.run()
segments = result["selected_segments"]
continuity_error = max(float(np.max(np.abs(np.asarray(segments[i]["samples_deg"][-1]) - np.asarray(segments[i + 1]["samples_deg"][0])))) for i in range(len(segments) - 1))
result["maximum_continuity_error_deg"] = continuity_error
result["continuity_passed"] = continuity_error < 1.0e-4
result["passed"] = bool(result["continuity_passed"] and result["maximum_endpoint_error_deg"] < 1.0e-4)
output = PROJECT / ".runtime/right_cumotion_plan.json"
output.write_text(json.dumps(result, indent=2), encoding="utf-8")
if not result["passed"]: raise RuntimeError("Generated right-arm plan failed validation")
BRIDGE_RESULT = {"ok": True, "output": str(output), "segments": len(segments), "total_joint_length_rad": result["total_joint_length_rad"]}
