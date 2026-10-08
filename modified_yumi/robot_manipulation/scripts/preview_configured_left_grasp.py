"""Preview only the configured left grasp with open blue fingers."""
import asyncio, builtins, json
from pathlib import Path
import numpy as np
import omni.kit.app, omni.timeline
from isaacsim.core.utils.viewports import set_camera_view
import omni.kit.viewport.utility
from bimanual.configuration import load_config
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage

project=Path(__file__).resolve().parents[1]
settings=json.loads((project/"config/left_cumotion_pipeline.json").read_text())
config=load_config(project/"config/bimanual_pick_place.json")
stage=active_stage();controller=DualArmDriveController(stage)
controller.command_arm("l",np.asarray(settings["fixed_poses_deg"]["grasp"],float),synchronize_state=True)
controller.command_arm("r",config.right_park_pose_deg,synchronize_state=True)
controller.command_gripper("l",config.open_gripper_m,80.)
viewport=omni.kit.viewport.utility.get_active_viewport()
# Inspect along the housing's lateral axis so vertical jaw alignment and the
# amount of bulky-shell intrusion are visible without perspective ambiguity.
set_camera_view(eye=[.105,-.42,.305],target=[.105,-.025,.305],camera_prim_path=str(viewport.get_active_camera()))
async def settle():
 timeline=omni.timeline.get_timeline_interface();timeline.play();app=omni.kit.app.get_app()
 for _ in range(45):await app.next_update_async()
 timeline.pause()
builtins._configured_left_grasp_preview=asyncio.ensure_future(settle())
CONNECTOR_RESULT={"accepted":True,"pose_deg":settings["fixed_poses_deg"]["grasp"]}
