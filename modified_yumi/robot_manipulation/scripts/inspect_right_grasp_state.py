import json
from pathlib import Path

from pxr import Usd, UsdGeom
import omni.usd


stage = omni.usd.get_context().get_stage()
root = "/yumi"


def world_position(path):
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return None
    matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return list(matrix.ExtractTranslation())


def world_bounds(path):
    prim = stage.GetPrimAtPath(path)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return {"min": list(box.GetMin()), "max": list(box.GetMax())}


data = {"jaws": {}, "pads": {}}
chip_proxy = "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__RaspberryPi_Fixturev31_gNvJ/tn__PI_HOUSING_05_26_211_xc0/Body1/dynamic_collision_proxy"
data["chip_proxy"] = {
    "position": world_position(chip_proxy),
    "bounds": world_bounds(chip_proxy),
}
for ending in ("joint", "joint_m"):
    prim = stage.GetPrimAtPath(f"{root}/joints/gripper_r_{ending}")
    data["jaws"][ending] = {
        "state_m": prim.GetAttribute("state:linear:physics:position").Get(),
        "target_m": prim.GetAttribute("drive:linear:physics:targetPosition").Get(),
        "force_n": prim.GetAttribute("drive:linear:physics:maxForce").Get(),
        "body0": [str(path) for path in prim.GetRelationship("physics:body0").GetTargets()],
        "body1": [str(path) for path in prim.GetRelationship("physics:body1").GetTargets()],
    }
for side in ("l", "r"):
    link = f"{root}/gripper_r_finger_{side}"
    data["pads"][side] = {
        "link": world_position(link),
        "pad": world_position(f"{link}/flat_grasp_pad"),
        "pad_bounds": world_bounds(f"{link}/flat_grasp_pad"),
    }

project = Path(__file__).resolve().parents[1]
out = project / ".runtime/right_grasp_state.json"
out.write_text(json.dumps(data, indent=2), encoding="utf-8")
CONNECTOR_RESULT = data
