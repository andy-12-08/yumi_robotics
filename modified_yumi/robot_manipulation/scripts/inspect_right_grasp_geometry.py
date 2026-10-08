"""Capture live right-pad and chip geometry for grasp calibration."""

import json
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom

from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage


project = Path(__file__).resolve().parents[1]
stage = active_stage()


def center(path: str) -> list[float]:
    matrix = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return [float(value) for value in matrix.ExtractTranslation()]


chip = next(prim for prim in stage.Traverse() if str(prim.GetPath()).endswith("tn__PI_HOUSING_05_26_211_xc0/Body1"))
lo, hi = bounds_min_max(chip)
rows = {
    "chip_path": str(chip.GetPath()),
    "chip_bounds_min_m": np.asarray(lo, float).tolist(),
    "chip_bounds_max_m": np.asarray(hi, float).tolist(),
    "chip_center_m": ((np.asarray(lo, float) + np.asarray(hi, float)) * 0.5).tolist(),
    "left_pad_center_m": center("/yumi/gripper_r_finger_l/flat_grasp_pad"),
    "right_pad_center_m": center("/yumi/gripper_r_finger_r/flat_grasp_pad"),
}
out = project / ".runtime/right_grasp_geometry.json"
out.write_text(json.dumps(rows, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "output": str(out), **rows}
