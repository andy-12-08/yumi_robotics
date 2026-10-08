"""Generate the complete pre-motion left-arm plan in the live Isaac stage."""

import json
import importlib
from pathlib import Path
import sys
import numpy as np

SCRIPTS = Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
importlib.invalidate_caches()
for module_name in tuple(sys.modules):
    if module_name == "cumotion_pipeline" or module_name.startswith("cumotion_pipeline."):
        del sys.modules[module_name]

from bimanual.configuration import load_config
from bimanual.runtime import active_stage
try:
    from cumotion_pipeline import PhasedCumotionPipeline
    from cumotion_pipeline.assets import RobotAssetFactory
    from cumotion_pipeline.backend import CumotionBackend
    from cumotion_pipeline.world import PlanningWorldFactory
except ModuleNotFoundError as error:
    raise ModuleNotFoundError(
        f"{error}; scripts={SCRIPTS}; exists={(SCRIPTS / 'cumotion_pipeline').exists()}; "
        f"sys_path_head={sys.path[:5]}"
    ) from error


PROJECT = Path(__file__).resolve().parents[1]
REPOSITORY = PROJECT.parents[1]
settings = json.loads((PROJECT / "config/left_cumotion_pipeline.json").read_text(encoding="utf-8"))
task_config = load_config(PROJECT / "config/bimanual_pick_place.json")
from isaacsim.robot_motion.cumotion import CumotionWorldInterface, GraphBasedMotionPlanner, load_cumotion_robot
prime_assets = RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", settings).build("empty")
prime_robot = load_cumotion_robot(prime_assets)
prime_planner = GraphBasedMotionPlanner(prime_robot, CumotionWorldInterface(), tool_frame="gripper_l_tcp")
prime_default = np.asarray(prime_robot.robot_description.default_cspace_configuration(), float)
prime_planner.plan_to_cspace_target(
    prime_default, np.radians(settings["fixed_poses_deg"]["home_clear"])
)
prime_planner.plan_to_cspace_target(
    np.radians(settings["fixed_poses_deg"]["home_clear"]),
    np.radians(settings["fixed_poses_deg"]["approach_clear"]),
)
loaded_assets = RobotAssetFactory(REPOSITORY, PROJECT / ".runtime", settings).build("loaded")
loaded_prime_robot = load_cumotion_robot(loaded_assets)
loaded_prime_planner = GraphBasedMotionPlanner(
    loaded_prime_robot, CumotionWorldInterface(), tool_frame="gripper_l_tcp"
)
loaded_prime_planner.plan_to_cspace_target(
    np.asarray(loaded_prime_robot.robot_description.default_cspace_configuration(), float),
    np.radians(settings["fixed_poses_deg"]["transport_clear"]),
)
loaded_prime_planner.plan_to_cspace_target(
    np.radians(settings["fixed_poses_deg"]["transport_clear"]),
    np.radians(settings["fixed_poses_deg"]["carry"]),
)
pipeline = PhasedCumotionPipeline(REPOSITORY, PROJECT, active_stage(), task_config, settings)
planning_world = PlanningWorldFactory(active_stage(), task_config, settings)
(PROJECT / ".runtime/planning_obstacle_debug.json").write_text(
    json.dumps([
        {"path": row[0], "center": np.asarray(row[1]).tolist(), "size": np.asarray(row[2]).tolist()}
        for row in planning_world.obstacle_boxes()
    ], indent=2), encoding="utf-8"
)
pipeline.backends["empty"] = CumotionBackend(prime_assets, planning_world, settings)
pipeline.backends["loaded"] = CumotionBackend(loaded_assets, planning_world, settings)
result = pipeline.run()
# The connector can retain a pre-edit imported pipeline module. Re-evaluate the
# serialized numerical contract here as well; float32 cuMotion endpoint noise
# below 1e-4 degree is not a physical discontinuity.
segments = result["selected_segments"]
continuity_error = max(
    float(np.max(np.abs(np.asarray(segments[i]["samples_deg"][-1]) - np.asarray(segments[i + 1]["samples_deg"][0]))))
    for i in range(len(segments) - 1)
)
result["maximum_continuity_error_deg"] = continuity_error
result["continuity_passed"] = continuity_error < 1.0e-4
result["passed"] = bool(result["continuity_passed"] and result["maximum_endpoint_error_deg"] < 1.0e-4)
output = PROJECT / ".runtime/left_cumotion_plan.json"
output.write_text(json.dumps(result, indent=2), encoding="utf-8")
if not result["passed"]:
    raise RuntimeError("Generated plan failed endpoint or continuity validation")
BRIDGE_RESULT = {
    "ok": True,
    "output": str(output),
    "segments": len(result["selected_segments"]),
    "total_joint_length_rad": result["total_joint_length_rad"],
    "obstacle_count": len(result["obstacles"]),
}
