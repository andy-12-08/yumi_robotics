"""Save the current autonomy RGB-D camera image for orientation debugging."""

import asyncio
import builtins
from pathlib import Path

import numpy as np
import omni.kit.app


ROOT = Path(__file__).resolve().parents[1]


async def capture():
    from PIL import Image

    for _ in range(8):
        await omni.kit.app.get_app().next_update_async()
    controller = builtins._yumi_final_autonomous_pick_place
    rgb = controller.camera.get_rgb(device="cpu")
    if rgb is None:
        raise RuntimeError("RGB-D camera returned no frame")
    Image.fromarray(np.asarray(rgb, dtype=np.uint8)).save(ROOT / "rgbd_camera_debug.png")


builtins._yumi_rgbd_debug_task = asyncio.ensure_future(capture())
