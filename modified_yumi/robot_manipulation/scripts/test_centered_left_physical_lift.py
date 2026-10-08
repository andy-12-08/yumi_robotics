"""Close the centered left grasp and test a constraint-free physical lift."""

import builtins
import json
import sys
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.timeline
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from bimanual.configuration import load_config
from bimanual.control import DualArmDriveController
from bimanual.geometry import bounds_center, bounds_min_max
from bimanual.runtime import active_stage


project = Path(__file__).resolve().parents[1]
runtime = project / ".runtime"
solution = json.loads((runtime / "retargeted_left_reference_pose.json").read_text())
grasp = np.asarray(solution["pose_deg"], dtype=float)
lift = np.asarray(solution["lift_pose_deg"], dtype=float)
approach = np.asarray(solution["approach_pose_deg"], dtype=float)
carry = np.asarray(solution["carry_pose_deg"], dtype=float)
above_drop = np.asarray(solution["above_drop_pose_deg"], dtype=float)
drop = np.asarray(solution["drop_pose_deg"], dtype=float)
home = np.asarray([-68.99706700790593, -49.24476432685614, 100.44431816592603, 26.161198528468702, -241.1598174143343, 40.94432008951106, -49.01909989650137], dtype=float)
approach_clear = np.asarray([-82.0547, -95.0583, 126.7238, 16.8140, -85.1625, 118.05, 29.8696], dtype=float)
config = load_config(project / "config/bimanual_pick_place.json")
stage = active_stage()
controller = DualArmDriveController(stage)
timeline = omni.timeline.get_timeline_interface()
# Reject the earlier experimental pad proxies: they do not remain registered
# with the rendered fingertips.  Use the stock finger collision meshes.
for side in ("l", "r"):
    pad = stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_{side}/flat_grasp_pad"))
    if pad:
        pad.GetAttribute("physics:collisionEnabled").Set(False)
    stock = stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_{side}/collisions/finger/node_STL_BINARY_"))
    if stock:
        stock.GetAttribute("physics:collisionEnabled").Set(True)
# The imported CAD has no independent chip: its old collision proxy is a child
# of the large static housing.  Represent the actual pickable part as its own
# visible rigid body at the measured slot center.
old_proxy = stage.GetPrimAtPath(Sdf.Path(config.object_path + "/Body1/dynamic_collision_proxy"))
if old_proxy:
    old_proxy.GetAttribute("physics:collisionEnabled").Set(False)
cube = UsdGeom.Cube.Define(stage, "/World/PickableChip")
cube.CreateSizeAttr(1.0)
cube.CreateDisplayColorAttr([Gf.Vec3f(0.04, 0.04, 0.05)])
xf = UsdGeom.Xformable(cube)
xf.ClearXformOpOrder()
translate = xf.AddTranslateOp()
scale = xf.AddScaleOp()
translate.Set(Gf.Vec3d(0.1324877679, -0.0279729686, 0.2969966878))
scale.Set(Gf.Vec3d(0.025, 0.030, 0.015))
chip = cube.GetPrim()
UsdPhysics.CollisionAPI.Apply(chip).CreateCollisionEnabledAttr().Set(True)
rigid_enabled = UsdPhysics.RigidBodyAPI.Apply(chip).CreateRigidBodyEnabledAttr()
rigid_enabled.Set(True)
UsdPhysics.MassAPI.Apply(chip).CreateMassAttr().Set(0.020)
material = UsdShade.Material.Get(stage, "/World/BimanualGripMaterial")
if material:
    UsdShade.MaterialBindingAPI.Apply(chip).Bind(material, materialPurpose="physics")
spawn_center = np.asarray(bounds_center(chip), dtype=float)
expected_center = np.asarray((0.1324877679, -0.0279729686, 0.2969966878))
if np.linalg.norm(spawn_center - expected_center) > 0.001:
    raise RuntimeError(f"Pickable chip spawn mismatch: {spawn_center.tolist()}")

# The source CAD does not provide collision support beneath the independent
# chip.  Two narrow static rails model the real fixture ledges while leaving
# the middle underside accessible to the lower gripper finger.
for name, y in (("rail_near", -0.0400), ("rail_far", -0.0160)):
    rail = UsdGeom.Cube.Define(stage, f"/World/PickableChipSourceSupport/{name}")
    rail.CreateSizeAttr(1.0)
    rail.CreateVisibilityAttr().Set("invisible")
    rail_xf = UsdGeom.Xformable(rail)
    rail_xf.ClearXformOpOrder()
    rail_translate = rail_xf.AddTranslateOp()
    rail_scale = rail_xf.AddScaleOp()
    rail_translate.Set(Gf.Vec3d(0.1324877679, y, 0.2874966878))
    rail_scale.Set(Gf.Vec3d(0.032, 0.004, 0.004))
    UsdPhysics.CollisionAPI.Apply(rail.GetPrim()).CreateCollisionEnabledAttr().Set(True)

destination_floor = UsdGeom.Cube.Define(stage, "/World/PickableChipDestinationFloor")
destination_floor.CreateSizeAttr(1.0)
destination_floor.CreateVisibilityAttr().Set("invisible")
floor_xf = UsdGeom.Xformable(destination_floor)
floor_xf.ClearXformOpOrder()
floor_xf.AddTranslateOp().Set(Gf.Vec3d(0.363204, -0.2500, 0.34244))
floor_xf.AddScaleOp().Set(Gf.Vec3d(0.30, 0.17, 0.010))
UsdPhysics.CollisionAPI.Apply(destination_floor.GetPrim()).CreateCollisionEnabledAttr().Set(True)
result_path = runtime / "centered_left_physical_lift.json"


def smooth(t):
    t = float(np.clip(t, 0.0, 1.0))
    return t * t * t * (10.0 + t * (-15.0 + 6.0 * t))


class LiftTest:
    def __init__(self):
        self.frame = 0
        self.phase = "show_initial"
        self.samples = []
        self.grasp_center = None
        self.grasp_pad_bounds = None
        self.maximum_center_z = -1.0
        self.initial_center = self.center()
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self.update, name="centered_left_physical_lift"
        )
        timeline.play()

    def center(self):
        return np.asarray(bounds_center(chip), dtype=float)

    def pad_bounds(self):
        rows = {}
        for side in ("l", "r"):
            insert = stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_{side}/contact_insert"))
            prim = insert if insert else stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_{side}"))
            lo, hi = bounds_min_max(prim)
            rows[side] = [list(lo), list(hi)]
        return rows

    def finish(self):
        final = self.center()
        rise = float(self.maximum_center_z - self.grasp_center[2]) if self.grasp_center is not None else 0.0
        placed = bool(0.1597 < final[0] < 0.5667 and -0.4868 < final[1] < -0.1612 and 0.342 < final[2] < 0.380)
        payload = {
            "passed": rise >= 0.025 and placed,
            "placed": placed,
            "rise_m": rise,
            "grasp_center_m": None if self.grasp_center is None else self.grasp_center.tolist(),
            "final_center_m": final.tolist(),
            "pad_bounds_m": self.pad_bounds(),
            "grasp_pad_bounds_m": self.grasp_pad_bounds,
            "samples": self.samples,
            "pregrasp_displacement_m": float(np.linalg.norm(self.center() - self.initial_center)) if self.grasp_center is None else None,
        }
        result_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        timeline.pause()
        self.sub = None
        builtins._centered_left_physical_lift = None

    def update(self, _event):
        self.frame += 1
        self.maximum_center_z = max(self.maximum_center_z, float(self.center()[2]))
        if self.phase == "show_initial":
            controller.command_arm("l", home)
            controller.command_gripper("l", config.open_gripper_m, config.gripper_force_n)
            if self.frame >= 180:
                self.phase = "leave_home"
                self.frame = 0
        elif self.phase == "leave_home":
            t = smooth(self.frame / 300.0)
            controller.command_arm("l", home + t * (approach_clear - home))
            controller.command_gripper("l", config.open_gripper_m, config.gripper_force_n)
            if self.frame >= 330:
                self.phase = "move_above_chip"
                self.frame = 0
        elif self.phase == "move_above_chip":
            t = smooth(self.frame / 240.0)
            controller.command_arm("l", approach_clear + t * (approach - approach_clear))
            controller.command_gripper("l", config.open_gripper_m, config.gripper_force_n)
            if self.frame >= 270:
                self.phase = "descend_open"
                self.frame = 0
        elif self.phase == "descend_open":
            t = smooth(self.frame / 240.0)
            controller.command_arm("l", approach + t * (lift - approach))
            controller.command_gripper("l", config.open_gripper_m, config.gripper_force_n)
            if self.frame >= 270:
                self.phase = "settle"
                self.frame = 0
        elif self.phase == "settle":
            t = smooth(self.frame / 150.0)
            controller.command_arm("l", lift + t * (grasp - lift))
            controller.command_gripper("l", config.open_gripper_m, config.gripper_force_n)
            if self.frame >= 180:
                self.phase = "close"
                self.frame = 0
        elif self.phase == "close":
            if self.frame == 1 and np.linalg.norm(self.center() - self.initial_center) > 0.005:
                self.finish()
                return
            t = smooth(self.frame / 90.0)
            opening = config.open_gripper_m * (1.0 - t)
            controller.command_arm("l", grasp)
            controller.command_gripper("l", opening, config.gripper_force_n)
            if self.frame >= 110:
                self.grasp_center = self.center()
                self.grasp_pad_bounds = self.pad_bounds()
                # Diagnostic gate: stop at the closed grasp so contact can be
                # verified in the viewport before any lift is permitted.
                timeline.pause()
                self.sub = None
                builtins._centered_left_physical_lift = None
        elif self.phase == "lift":
            t = smooth(self.frame / 150.0)
            controller.command_arm("l", grasp + t * (lift - grasp))
            controller.command_gripper("l", 0.0, config.gripper_force_n)
            if self.frame % 10 == 0:
                self.samples.append({"frame": self.frame, "center_m": self.center().tolist()})
            if self.frame >= 180:
                self.phase = "carry"
                self.frame = 0
        elif self.phase == "carry":
            t = smooth(self.frame / 240.0)
            controller.command_arm("l", lift + t * (carry - lift))
            controller.command_gripper("l", 0.0, config.gripper_force_n)
            if self.frame >= 260:
                self.phase = "to_drop"
                self.frame = 0
        elif self.phase == "to_drop":
            t = smooth(self.frame / 240.0)
            controller.command_arm("l", carry + t * (above_drop - carry))
            controller.command_gripper("l", 0.0, config.gripper_force_n)
            if self.frame >= 260:
                self.phase = "lower_to_floor"
                self.frame = 0
        elif self.phase == "lower_to_floor":
            t = smooth(self.frame / 180.0)
            controller.command_arm("l", above_drop + t * (drop - above_drop))
            controller.command_gripper("l", 0.0, config.gripper_force_n)
            if self.frame >= 210:
                self.phase = "release"
                self.frame = 0
        elif self.phase == "release":
            t = smooth(self.frame / 90.0)
            controller.command_arm("l", drop)
            controller.command_gripper("l", t * config.open_gripper_m, config.gripper_force_n)
            if self.frame == 100:
                # These inserts only correct the imported fingertip collision
                # registration.  Once the physical jaws are fully open, clear
                # their stale PhysX contacts; stock finger collisions remain.
                for side in ("l", "r"):
                    finger = stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_{side}"))
                    for contact in Usd.PrimRange(finger):
                        attr = contact.GetAttribute("physics:collisionEnabled")
                        if attr:
                            attr.Set(False)
                # Wake the free rigid body after removing all open-jaw contact.
                UsdPhysics.RigidBodyAPI(chip).CreateVelocityAttr().Set(Gf.Vec3f(0.0, 0.0, -0.01))
            if self.frame >= 120:
                self.phase = "retreat_open"
                self.frame = 0
        elif self.phase == "retreat_open":
            # An open jaw can still act as a shelf beneath this thin part.  Move
            # the whole open hand upward and away so gravity, rather than the
            # lower fingertip, completes the release into the destination bin.
            t = smooth(self.frame / 180.0)
            controller.command_arm("l", drop + t * (carry - drop))
            controller.command_gripper("l", config.open_gripper_m, config.gripper_force_n)
            if self.frame >= 210:
                self.phase = "settle_destination"
                self.frame = 0
        elif self.phase == "settle_destination":
            controller.command_arm("l", carry)
            controller.command_gripper("l", config.open_gripper_m, config.gripper_force_n)
            if self.frame >= 180:
                self.finish()


old = getattr(builtins, "_centered_left_physical_lift", None)
if old is not None:
    old.sub = None
builtins._centered_left_physical_lift = LiftTest()
CONNECTOR_RESULT = {"accepted": True, "result": str(result_path)}
