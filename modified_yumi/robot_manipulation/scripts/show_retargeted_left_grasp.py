"""Apply the retargeted left grasp, settle physics, then pause for inspection."""

import asyncio
import builtins
import json
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.timeline
from isaacsim.core.utils.viewports import set_camera_view
import omni.kit.viewport.utility

from bimanual.configuration import load_config
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage


project = Path(__file__).resolve().parents[1]
solution = json.loads((project / ".runtime/retargeted_left_reference_pose.json").read_text())
# The grasp itself can be inspected independently of later carry/drop IK.

stage = active_stage()
config = load_config(project / "config/bimanual_pick_place.json")
controller = DualArmDriveController(stage)
timeline = omni.timeline.get_timeline_interface()
pose = np.asarray(solution["pose_deg"], dtype=float)

controller.command_arm("l", pose, synchronize_state=True)
controller.command_arm("r", config.right_park_pose_deg, synchronize_state=True)
controller.command_gripper("l", 0.025, config.gripper_force_n)

viewport = omni.kit.viewport.utility.get_active_viewport()
set_camera_view(
    eye=[0.43, -0.48, 0.48],
    target=[0.1325, -0.0280, 0.2970],
    camera_prim_path=str(viewport.get_active_camera()),
)

async def _settle_and_pause():
    timeline.play()
    app = omni.kit.app.get_app()
    for _ in range(45):
        await app.next_update_async()
    timeline.pause()

builtins._codex_static_grasp_task = asyncio.ensure_future(_settle_and_pause())
CONNECTOR_RESULT = {"accepted": True, "pose_deg": pose.tolist(), "settling_frames": 45}
