"""
Stage 3 visual replay for the Isaac UI.

Run directly in Isaac Sim Script Editor:

exec(open("scripts/stage3_visual_replay.py", "r", encoding="utf-8").read())

Expected starting condition:
- Stage 2 grasp setup is already present.
- Cube is between the right gripper fingers.
- Timeline is stopped before running this script.

This uses Isaac's normal timeline/update loop and leaves the robot at the final
returned pose for inspection.
"""

import builtins
import json
from pathlib import Path

import carb
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom


def resolve_project_root():
    candidates = []
    if "__file__" in globals():
        candidates.append(Path(__file__).resolve().parents[1])
    cwd = Path.cwd()
    candidates.extend([cwd, cwd.parent])
    for candidate in candidates:
        if (candidate / "yumi" / "yumi_description" / "urdf" / "yumi.urdf").exists():
            return candidate
    return candidates[0]


PROJECT_ROOT = resolve_project_root()
OUT = PROJECT_ROOT / "stage3_visual_replay_result.json"
CUBE_PATH = "/World/Hold_Test_Cube_35mm"

RIGHT_ARM_JOINTS = [
    "/yumi/joints/yumi_joint_1_r",
    "/yumi/joints/yumi_joint_2_r",
    "/yumi/joints/yumi_joint_7_r",
    "/yumi/joints/yumi_joint_3_r",
    "/yumi/joints/yumi_joint_4_r",
    "/yumi/joints/yumi_joint_5_r",
    "/yumi/joints/yumi_joint_6_r",
]
GRIPPER_JOINTS = ["/yumi/joints/gripper_r_joint", "/yumi/joints/gripper_r_joint_m"]
FINGER_LINKS = ["/yumi/gripper_r_finger_l", "/yumi/gripper_r_finger_r"]

RIGHT_START_DEG = [-45, -25, 25, 35, -20, 25, 15]
POSES = {
    "small_lift": [-45, -31, 31, 42, -20, 30, 15],
    "sweep_right": [-35, -29, 31, 43, -13, 31, 24],
    "sweep_left": [-55, -29, 31, 43, -27, 31, 6],
    "combined_large": [-34, -40, 42, 54, -12, 40, 24],
    "return_start": RIGHT_START_DEG,
}

SETTLE_FRAMES = 150
SEGMENTS = [
    ("small_lift", 150),
    ("sweep_right", 180),
    ("sweep_left", 240),
    ("combined_large", 240),
    ("return_start", 240),
]
FINAL_HOLD_FRAMES = 240


def set_attr(prim, name, value, type_name=None):
    attr = prim.GetAttribute(name)
    if not attr and type_name is not None:
        attr = prim.CreateAttribute(name, type_name)
    if attr:
        attr.Set(value)


def set_arm_target(stage, pose):
    for path, value in zip(RIGHT_ARM_JOINTS, pose):
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        set_attr(prim, "drive:angular:physics:targetPosition", float(value), Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:angular:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:angular:physics:stiffness", 9000.0, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:angular:physics:damping", 900.0, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:angular:physics:maxForce", 10000.0, Sdf.ValueTypeNames.Float)


def keep_gripper_closed(stage):
    for path in GRIPPER_JOINTS:
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        set_attr(prim, "drive:linear:physics:targetPosition", 0.006, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:linear:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:linear:physics:stiffness", 12000.0, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:linear:physics:damping", 1200.0, Sdf.ValueTypeNames.Float)
        set_attr(prim, "drive:linear:physics:maxForce", 6000.0, Sdf.ValueTypeNames.Float)


def smoothstep(t):
    return t * t * (3.0 - 2.0 * t)


def lerp_pose(a, b, alpha):
    return [x + (y - x) * alpha for x, y in zip(a, b)]


def world_translation(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return None
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()


def finger_reference(stage):
    local_x_mid = (-0.010890611447393894 + 0.024500317871570587) / 2.0
    local_y_mid = (-0.00485157361254096 + 0.016693616285920143) / 2.0
    local_z_tip = 0.052156250923871994
    local_z_body = 0.025078125414438546
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    tips = []
    bodies = []
    for path in FINGER_LINKS:
        prim = stage.GetPrimAtPath(path)
        if not prim:
            return None
        mat = cache.GetLocalToWorldTransform(prim)
        tips.append(mat.Transform(Gf.Vec3d(local_x_mid, local_y_mid, local_z_tip)))
        bodies.append(mat.Transform(Gf.Vec3d(local_x_mid, local_y_mid, local_z_body)))
    midpoint = (tips[0] + tips[1]) * 0.5
    body_midpoint = (bodies[0] + bodies[1]) * 0.5
    return midpoint, (midpoint - body_midpoint).GetNormalized()


def cube_to_pad(stage):
    cube = world_translation(stage, CUBE_PATH)
    ref = finger_reference(stage)
    if cube is None or ref is None:
        return None
    pad, _axis = ref
    return float((cube - pad).GetLength())


def build_timeline():
    timeline = []
    current_pose = RIGHT_START_DEG
    frame_start = SETTLE_FRAMES
    for name, frames in SEGMENTS:
        target_pose = POSES[name]
        timeline.append(
            {
                "name": name,
                "start_frame": frame_start,
                "end_frame": frame_start + frames,
                "frames": frames,
                "from_pose": current_pose,
                "to_pose": target_pose,
            }
        )
        frame_start += frames
        current_pose = target_pose
    return timeline


class MultiDirectionVisual:
    def __init__(self):
        self.stage = omni.usd.get_context().get_stage()
        self.timeline = omni.timeline.get_timeline_interface()
        self.motion_timeline = build_timeline()
        self.frame = 0
        self.done = False
        self.samples = []
        self.start_cube = world_translation(self.stage, CUBE_PATH)
        self.start_dist = cube_to_pad(self.stage)
        self.subscription = None
        self.total_frames = SETTLE_FRAMES + sum(frames for _name, frames in SEGMENTS) + FINAL_HOLD_FRAMES

    def start(self):
        if not self.stage.GetPrimAtPath("/yumi"):
            raise RuntimeError("Missing /yumi. Open the YuMi stage first.")
        if not self.stage.GetPrimAtPath(CUBE_PATH):
            raise RuntimeError("Missing /World/Hold_Test_Cube_35mm. Apply the Stage 2 hold setup first.")

        keep_gripper_closed(self.stage)
        set_arm_target(self.stage, RIGHT_START_DEG)
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/yumi", CUBE_PATH], True)

        stream = omni.kit.app.get_app().get_update_event_stream()
        self.subscription = stream.create_subscription_to_pop(self.on_update, name="yumi_stage3_visual_replay")
        self.timeline.play()
        carb.log_info("YuMi Stage 3 visual replay started.")

    def segment_for_frame(self, frame):
        for segment in self.motion_timeline:
            if segment["start_frame"] <= frame < segment["end_frame"]:
                return segment
        return None

    def on_update(self, _event):
        if self.done:
            return

        keep_gripper_closed(self.stage)
        if self.frame < SETTLE_FRAMES:
            phase = "settle"
            set_arm_target(self.stage, RIGHT_START_DEG)
        else:
            segment = self.segment_for_frame(self.frame)
            if segment is None:
                phase = "final_hold"
                set_arm_target(self.stage, RIGHT_START_DEG)
            else:
                phase = segment["name"]
                local = self.frame - segment["start_frame"]
                alpha = smoothstep(local / float(max(1, segment["frames"] - 1)))
                set_arm_target(self.stage, lerp_pose(segment["from_pose"], segment["to_pose"], alpha))

        boundary_frames = [0, SETTLE_FRAMES, self.total_frames - 1]
        for segment in self.motion_timeline:
            boundary_frames.append(segment["end_frame"] - 1)
        if self.frame in boundary_frames:
            cube = world_translation(self.stage, CUBE_PATH)
            self.samples.append(
                {
                    "frame": self.frame,
                    "phase": phase,
                    "cube_center": [float(cube[0]), float(cube[1]), float(cube[2])] if cube else None,
                    "cube_to_pad_m": cube_to_pad(self.stage),
                }
            )

        self.frame += 1
        if self.frame >= self.total_frames:
            self.finish()

    def finish(self):
        self.done = True
        final_cube = world_translation(self.stage, CUBE_PATH)
        final_dist = cube_to_pad(self.stage)
        passed = bool(final_cube and final_cube[2] > 0.10 and final_dist is not None and final_dist < 0.065)
        result = {
            "passed": passed,
            "visual_case": "stage3_visual_replay",
            "segments": SEGMENTS,
            "frames": self.frame,
            "start_cube_center": [float(self.start_cube[0]), float(self.start_cube[1]), float(self.start_cube[2])] if self.start_cube else None,
            "start_cube_to_pad_m": self.start_dist,
            "final_cube_center": [float(final_cube[0]), float(final_cube[1]), float(final_cube[2])] if final_cube else None,
            "final_cube_to_pad_m": final_dist,
            "samples": self.samples,
            "stage_left": "playing_or_paused_at_final_return_pose",
        }
        OUT.write_text(json.dumps(result, indent=2))
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/yumi", CUBE_PATH], True)
        carb.log_info(f"YuMi Stage 3 visual replay finished: {json.dumps(result)}")


old = getattr(builtins, "_yumi_stage3_visual_replay", None)
if old is not None and getattr(old, "subscription", None) is not None:
    old.done = True
    try:
        old.subscription.unsubscribe()
    except Exception:
        pass
    old.subscription = None

builtins._yumi_stage3_visual_replay = MultiDirectionVisual()
builtins._yumi_stage3_visual_replay.start()
