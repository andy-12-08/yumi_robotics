"""Report selected prims and likely chip/PCB prims in the live stage."""
import omni.usd
from pxr import UsdGeom

stage = omni.usd.get_context().get_stage()
selected = omni.usd.get_context().get_selection().get_selected_prim_paths()
likely = []
for prim in stage.Traverse():
    name = str(prim.GetPath()).lower()
    if any(token in name for token in ("chip", "pcb", "board", "circuit")):
        likely.append({"path": str(prim.GetPath()), "type": prim.GetTypeName(), "is_gprim": prim.IsA(UsdGeom.Gprim)})
CONNECTOR_RESULT = {"accepted": True, "selected": selected, "likely": likely}
