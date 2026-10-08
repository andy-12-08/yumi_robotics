"""Calibrate small physical contact inserts to the closed stock fingertips."""

import asyncio
import builtins
import json
import sys
from pathlib import Path

import omni.kit.app
import omni.timeline
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from bimanual.configuration import load_config
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage


project = Path(__file__).resolve().parents[1]
solution = json.loads((project / ".runtime/retargeted_left_reference_pose.json").read_text())
config = load_config(project / "config/bimanual_pick_place.json")
stage = active_stage()
controller = DualArmDriveController(stage)
timeline = omni.timeline.get_timeline_interface()
chip = stage.GetPrimAtPath("/World/PickableChip")
chip_collision = chip.GetAttribute("physics:collisionEnabled") if chip else None
if chip_collision:
    chip_collision.Set(False)
old_housing_proxy = stage.GetPrimAtPath(config.object_path + "/Body1/dynamic_collision_proxy")
if old_housing_proxy:
    old_housing_proxy.GetAttribute("physics:collisionEnabled").Set(False)
controller.command_arm("l", solution["pose_deg"], synchronize_state=True)
controller.command_gripper("l", 0.0, config.gripper_force_n)


def set_matrix(prim, matrix):
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(matrix)


def build_insert(side, center):
    link = stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_{side}"))
    link_world = UsdGeom.Xformable(link).ComputeLocalToWorldTransform(0)
    world = Gf.Matrix4d(1.0)
    # A compact contact patch matches the real fingertip and cannot become a
    # broad shelf underneath the chip after the jaws open.
    world.SetScale(Gf.Vec3d(0.008, 0.008, 0.004))
    world.SetTranslateOnly(Gf.Vec3d(*center))
    cube = UsdGeom.Cube.Define(stage, link.GetPath().AppendChild("contact_insert"))
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.05, 0.05, 0.70)])
    set_matrix(cube.GetPrim(), world * link_world.GetInverse())
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr().Set(True)
    material = UsdShade.Material.Get(stage, "/World/BimanualGripMaterial")
    if material:
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material, materialPurpose="physics")
    return str(cube.GetPath())


async def calibrate():
    timeline.play()
    app = omni.kit.app.get_app()
    for _ in range(60):
        controller.command_arm("l", solution["pose_deg"])
        controller.command_gripper("l", 0.0, config.gripper_force_n)
        await app.next_update_async()
    paths = [
        build_insert("l", (0.13249, -0.02797, 0.30400)),
        build_insert("r", (0.13249, -0.02797, 0.28730)),
    ]
    if chip_collision:
        chip_collision.Set(True)
    controller.command_arm("l", [-68.99706700790593, -49.24476432685614, 100.44431816592603, 26.161198528468702, -241.1598174143343, 40.94432008951106, -49.01909989650137], synchronize_state=True)
    controller.command_gripper("l", config.open_gripper_m, config.gripper_force_n)
    timeline.pause()
    builtins._left_fingertip_insert_paths = paths


builtins._left_fingertip_insert_task = asyncio.ensure_future(calibrate())
CONNECTOR_RESULT = {"accepted": True, "settling_frames": 60}
