"""Frame the left gripper and chip carrier for grasp inspection."""

import omni.kit.viewport.utility
from isaacsim.core.utils.viewports import set_camera_view
from pxr import UsdGeom

from bimanual.runtime import active_stage


viewport = omni.kit.viewport.utility.get_active_viewport()
camera_path = str(viewport.get_active_camera())
set_camera_view(
    eye=[-0.32, -0.38, 0.46],
    target=[0.1325, -0.0280, 0.2970],
    camera_prim_path=camera_path,
)
camera = UsdGeom.Camera(active_stage().GetPrimAtPath(camera_path))
camera.GetFocalLengthAttr().Set(82.0)
CONNECTOR_RESULT = {
    "accepted": True,
    "camera": camera_path,
    "eye": [-0.32, -0.38, 0.46],
    "target": [0.1325, -0.0280, 0.2970],
    "focal_length_mm": 82.0,
}
