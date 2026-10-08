"""Show one static side-entry left-arm grasp candidate for visual approval."""
import asyncio
from pathlib import Path
import sys

import numpy as np
import omni.kit.app
import omni.timeline
from pxr import Sdf, UsdGeom

PROJECT = Path(__file__).resolve().parents[1]
if str(PROJECT / "scripts") not in sys.path:
    sys.path.insert(0, str(PROJECT / "scripts"))

from bimanual.configuration import load_config
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage

CONFIG = load_config(PROJECT / "config/bimanual_pick_place.json")
# Collision-validated side-entry candidate saved by the earlier left grasp
# search.  Joint 7 keeps the jaws across the rim instead of presenting the
# wrist in the rejected overhead orientation.
POSE_DEG = np.asarray([
    -98.7759858626, -91.2821852213, 132.6924185556,
    13.1118178921, -112.1878462339, 115.4208133119,
    58.0223756530,
], dtype=float)


stage = active_stage()
timeline = omni.timeline.get_timeline_interface()
timeline.stop()
controller = DualArmDriveController(stage)
controller.command_arm("l", POSE_DEG, synchronize_state=True)
controller.command_arm("r", CONFIG.right_park_pose_deg, synchronize_state=True)
controller.command_gripper("l", 0.008, CONFIG.gripper_force_n)
rows = {}
for name in ("gripper_l_base", "gripper_l_finger_l", "gripper_l_finger_r"):
    prim = stage.GetPrimAtPath(Sdf.Path(f"{CONFIG.robot_root_path}/{name}"))
    matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
    rows[name] = {
        "translation_m": list(matrix.ExtractTranslation()),
        "matrix": [list(row) for row in matrix],
    }
CONNECTOR_RESULT = {"accepted": True, "pose_deg": POSE_DEG.tolist(), "geometry": rows}
