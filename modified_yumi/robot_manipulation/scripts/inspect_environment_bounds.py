"""Report bounds used to construct physical/planning environment proxies."""

from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage


stage = active_stage()
root = "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4"
names = (
    "tn__PhysicalAI_Tablev91_aKX8w8/tn__TopPlateRightv51_pG9FgG",
    "tn__PhysicalAI_Tablev91_aKX8w8/tn__TopPlateLeftv31_oF9EkF",
)
rows = []
for name in names:
    path = f"{root}/{name}"
    prim = stage.GetPrimAtPath(path)
    lo, hi = bounds_min_max(prim)
    rows.append({"path": path, "minimum_m": list(lo), "maximum_m": list(hi)})

CONNECTOR_RESULT = {"accepted": True, "bounds": rows}
