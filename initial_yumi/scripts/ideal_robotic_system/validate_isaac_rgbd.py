"""Isaac Script Editor/bridge validation for rendered RGB-D cube detection."""

import asyncio
import builtins
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
SCRIPTS = HERE.parent
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
from isaacsim.sensors.camera import Camera
from isaacsim.core.utils.rotations import lookat_to_quatf
from pxr import Gf, Usd, UsdGeom

from ideal_robotic_system.camera_perception import RgbdCameraPerception
from ideal_robotic_system.isaac_rgbd import BlueCubeRgbdPoseEstimator, IsaacCameraFrameSource


ROOT = HERE.parents[1]
OUT = ROOT / "ideal_robotic_system_rgbd_validation.json"
CUBE_PATH = "/World/Hold_Test_Cube_35mm"
CAMERA_PATH = "/World/IdealSystemRgbdCamera"


async def validate():
    camera_position_requested = Gf.Vec3f(0.334, -0.48, 0.28)
    camera_orientation_requested = lookat_to_quatf(
        Gf.Vec3f(0.334, -0.190, 0.0175), camera_position_requested, Gf.Vec3f(0.0, 0.0, 1.0)
    )
    imaginary = camera_orientation_requested.GetImaginary()
    camera_quaternion_wxyz = np.array([
        camera_orientation_requested.GetReal(), imaginary[0], imaginary[1], imaginary[2]
    ])
    camera = Camera(
        prim_path=CAMERA_PATH,
        position=np.array(camera_position_requested),
        orientation=camera_quaternion_wxyz,
        resolution=(640, 480),
        frequency=20,
    )
    camera.set_world_pose(
        position=np.array(camera_position_requested),
        orientation=camera_quaternion_wxyz,
        camera_axes="usd",
    )
    camera.set_clipping_range(near_distance=0.01, far_distance=10.0)
    camera.initialize()
    camera.add_distance_to_image_plane_to_frame()
    timeline = omni.timeline.get_timeline_interface()
    controller = getattr(builtins, "_yumi_final_autonomous_pick_place", None)
    if controller is not None and getattr(controller, "subscription", None) is not None:
        controller.done = True
        controller.subscription.unsubscribe()
        controller.subscription = None
    timeline.play()
    for _ in range(60):
        await omni.kit.app.get_app().next_update_async()
    source = IsaacCameraFrameSource(camera)
    frame = source.capture()
    rgb = np.asarray(frame.color, dtype=float)
    depth = np.asarray(frame.depth, dtype=float)
    try:
        from PIL import Image
        Image.fromarray(np.asarray(frame.color, dtype=np.uint8)).save(ROOT / "ideal_robotic_system_rgbd_frame.png")
    except Exception:
        pass
    camera_position, camera_orientation = camera.get_world_pose()
    camera_prim = omni.usd.get_context().get_stage().GetPrimAtPath(CAMERA_PATH)
    camera_matrix = UsdGeom.Xformable(camera_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    usd_forward = camera_matrix.TransformDir(Gf.Vec3d(0.0, 0.0, -1.0))
    diagnostics = {
        "rgb_shape": list(rgb.shape),
        "channel_min": [float(rgb[..., i].min()) for i in range(3)],
        "channel_max": [float(rgb[..., i].max()) for i in range(3)],
        "channel_mean": [float(rgb[..., i].mean()) for i in range(3)],
        "valid_depth_pixels": int(np.count_nonzero(np.isfinite(depth) & (depth > 0.0))),
        "camera_position": [float(value) for value in camera_position],
        "camera_orientation_wxyz": [float(value) for value in camera_orientation],
        "usd_forward_world": [float(value) for value in usd_forward],
    }
    class CapturedSource:
        def capture(self):
            return frame
    try:
        observation = RgbdCameraPerception(
            CapturedSource(), BlueCubeRgbdPoseEstimator(camera)
        ).observe("pick_cube")
    except Exception as exc:
        OUT.write_text(json.dumps({"passed": False, "error": repr(exc), "diagnostics": diagnostics}, indent=2), encoding="utf-8")
        timeline.pause()
        camera.destroy()
        return

    # Ground truth is consulted only to score the independent rendered result.
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(CUBE_PATH)
    matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    truth = matrix.ExtractTranslation()
    error = float(np.linalg.norm(np.asarray(observation.position_m) - np.asarray(truth)))
    payload = {
        "passed": error <= 0.01,
        "maximum_error_m": 0.01,
        "position_error_m": error,
        "observation": observation.model_dump(),
        "ground_truth_for_scoring_only": [float(truth[0]), float(truth[1]), float(truth[2])],
        "input_source": "rendered_rgb_plus_distance_to_image_plane",
        "diagnostics": diagnostics,
    }
    OUT.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    timeline.pause()
    camera.destroy()


async def run_with_report():
    try:
        await validate()
    except Exception as exc:
        OUT.write_text(json.dumps({"passed": False, "error": repr(exc)}, indent=2), encoding="utf-8")


asyncio.ensure_future(run_with_report())
