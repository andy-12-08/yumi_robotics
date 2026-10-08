"""Compute diagnostic clearances between left-arm proxy spheres and table boxes."""
import json, sys
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.world import PlanningWorldFactory

project = HERE.parent
repo = project.parents[1]
assets = repo / "initial_yumi/pick_place_single_arm/.runtime"
cfg = json.loads((project / "config/left_cumotion_pipeline.json").read_text())
stage = active_stage()
task = load_config(project / "config/bimanual_pick_place.json")
solver = LulaKinematicsSolver(
    str(assets / "yumi_lula_left_arm_descriptor.yaml"),
    str(assets / "cumotion_yumi_left_arm/robot.urdf"),
)
base = stage.GetPrimAtPath("/yumi/world/yumi_base_link")
matrix = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
quat = matrix.ExtractRotationQuat(); imag = quat.GetImaginary()
solver.set_robot_base_pose(
    np.asarray(matrix.ExtractTranslation()),
    np.asarray((quat.GetReal(), imag[0], imag[1], imag[2])),
)
spheres = {
    "yumi_link_1_l": [((0, 0, .05), .035)],
    "yumi_link_3_l": [((0, 0, .04), .035)],
    "yumi_link_5_l": [((0, 0, .03), .030)],
    "yumi_link_7_l": [((0, 0, .02), .025)],
    "gripper_l_base": [((0, 0, z), r) for z, r in ((.015,.030),(.045,.030),(.075,.030),(.105,.028),(.130,.025))],
}
boxes = PlanningWorldFactory(stage, task, cfg)._table_boxes()
margin = float(cfg["obstacle_safety_margin_m"])

def clearance(center, radius, box_center, box_size):
    lo, hi = box_center-box_size/2, box_center+box_size/2
    nearest = np.minimum(np.maximum(center, lo), hi)
    outside = float(np.linalg.norm(center-nearest))
    if outside > 0:
        return outside-radius-margin
    return -(radius+margin+float(np.min(np.r_[center-lo, hi-center])))

def audit(degrees):
    q = np.radians(degrees); rows = []
    for link, items in spheres.items():
        position, rotation = solver.compute_forward_kinematics(link, q)
        position, rotation = np.asarray(position), np.asarray(rotation)
        for index, (local, radius) in enumerate(items):
            center = position + rotation @ np.asarray(local)
            values = [clearance(center, radius, np.asarray(c), np.asarray(s)) for _, c, s in boxes]
            rows.append({"sphere": f"{link}:{index}", "center_m": center.tolist(), "radius_m": radius,
                         "minimum_clearance_m": min(values), "table_box": int(np.argmin(values))})
    return sorted(rows, key=lambda row: row["minimum_clearance_m"])

out = {name: audit(cfg["fixed_poses_deg"][name]) for name in ("home", "home_clear", "approach_clear", "pregrasp", "grasp")}
path = project / ".runtime/left_sphere_table_clearance.json"
path.write_text(json.dumps(out, indent=2))
CONNECTOR_RESULT = {"accepted": True, "output": str(path), "minimums": {name: rows[0] for name, rows in out.items()}}
