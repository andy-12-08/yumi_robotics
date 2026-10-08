"""Audit enabled colliders on the chip housing and nearby fixtures."""
import omni.usd
from pxr import UsdPhysics

stage = omni.usd.get_context().get_stage()
root = "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4"
targets = {
    "raspberry_pi_fixture": root + "/tn__RaspberryPi_Fixturev31_gNvJ",
    "housing_holder": root + "/tn__RaspberryPi_Fixturev31_gNvJ/tn__deloittesolderingCellraspberryPihousingHolder1_ka1MY0lL",
    "chip_housing": root + "/tn__RaspberryPi_Fixturev31_gNvJ/tn__PI_HOUSING_05_26_211_xc0",
    "destination_bin": root + "/tn__Binv53_f6x5",
}

rows = {}
for label, path in targets.items():
    prim = stage.GetPrimAtPath(path)
    enabled, disabled = [], []
    if prim:
        for child in stage.Traverse():
            child_path = str(child.GetPath())
            if child_path != path and not child_path.startswith(path + "/"):
                continue
            if child.HasAPI(UsdPhysics.CollisionAPI):
                value = child.GetAttribute("physics:collisionEnabled").Get()
                (enabled if value is True else disabled).append(child_path)
    rows[label] = {
        "path": path,
        "exists": bool(prim),
        "enabled_collider_count": len(enabled),
        "disabled_collider_count": len(disabled),
        "enabled_colliders": enabled,
        "disabled_colliders": disabled,
    }

CONNECTOR_RESULT = {"accepted": True, "targets": rows}
