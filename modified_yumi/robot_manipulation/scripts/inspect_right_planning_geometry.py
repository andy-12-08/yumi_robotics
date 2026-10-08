"""Dump right-arm endpoint TCPs and live obstacle bounds for planning diagnosis."""

import json
from pathlib import Path
import numpy as np
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver
from pxr import Usd, UsdGeom

from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage

PROJECT = Path(__file__).resolve().parents[1]
REPOSITORY = PROJECT.parents[1]
settings = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
task = json.loads((PROJECT / "config/bimanual_pick_place.json").read_text())
assets = REPOSITORY / "initial_yumi/pick_place_single_arm/.runtime"
stage = active_stage()
solver = LulaKinematicsSolver(str(assets / "yumi_lula_right_arm_descriptor.yaml"), str(assets / "cumotion_yumi_right_arm/robot.urdf"))
base = stage.GetPrimAtPath("/yumi/world/yumi_base_link")
matrix = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
translation = matrix.ExtractTranslation(); quaternion = matrix.ExtractRotationQuat(); imaginary = quaternion.GetImaginary()
solver.set_robot_base_pose(np.asarray(translation, float), np.asarray((quaternion.GetReal(), *imaginary), float))

result = {"bounds": {}, "mesh_bounds": {}, "tcp": {}, "right_link_bounds": {}, "base_to_world": [[float(matrix[i][j]) for j in range(4)] for i in range(4)], "world_to_base": [[float(matrix.GetInverse()[i][j]) for j in range(4)] for i in range(4)]}
for label in ("fixture", "housing"):
    root = stage.GetPrimAtPath(task[f"{label}_path"])
    lo, hi = bounds_min_max(root)
    result["bounds"][label] = {"min": list(lo), "max": list(hi)}
    result["mesh_bounds"][label] = []
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdGeom.Mesh):
            mesh_lo, mesh_hi = bounds_min_max(prim)
            result["mesh_bounds"][label].append({"path": str(prim.GetPath()), "min": list(mesh_lo), "max": list(mesh_hi)})
for name, degrees in settings["fixed_poses_deg"].items():
    position, rotation = solver.compute_forward_kinematics("gripper_r_tcp", np.radians(degrees))
    result["tcp"][name] = {"position": np.asarray(position, float).tolist(), "rotation": np.asarray(rotation, float).tolist()}
for index in range(1, 8):
    lo, hi = bounds_min_max(stage.GetPrimAtPath(f"/yumi/yumi_link_{index}_r"))
    result["right_link_bounds"][str(index)] = {"min": list(lo), "max": list(hi)}
output = PROJECT / ".runtime/right_planning_geometry.json"
output.write_text(json.dumps(result, indent=2))
CONNECTOR_RESULT = {"accepted": True, "output": str(output)}
