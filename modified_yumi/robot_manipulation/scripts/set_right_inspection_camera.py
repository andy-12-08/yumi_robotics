"""Position the active Isaac Sim viewport for right-arm clearance inspection."""

import omni.kit.viewport.utility
from isaacsim.core.utils.viewports import set_camera_view
from pxr import UsdGeom
from bimanual.runtime import active_stage


viewport = omni.kit.viewport.utility.get_active_viewport()
camera_path = viewport.get_active_camera()

# View from the robot's front-right at a shallow downward angle.  The target is
# between the YuMi torso, source housing, and right bin so all possible contact
# regions remain visible throughout the cycle.
set_camera_view(
    eye=[1.35, -1.55, 1.08],
    target=[0.10, -0.08, 0.43],
    camera_prim_path=str(camera_path),
)
UsdGeom.Camera(active_stage().GetPrimAtPath(str(camera_path))).GetFocalLengthAttr().Set(18.14756)

CONNECTOR_RESULT = {
    "accepted": True,
    "camera": str(camera_path),
    "position_m": [1.35, -1.55, 1.08],
    "target_m": [0.10, -0.08, 0.43],
}
