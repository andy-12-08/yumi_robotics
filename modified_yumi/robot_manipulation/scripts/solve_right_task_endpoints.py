"""Solve right-arm equivalents of the verified left-arm task endpoints."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver
from pxr import Usd, UsdGeom

from bimanual.geometry import bounds_min_max
from bimanual.runtime import active_stage


PROJECT = Path(__file__).resolve().parents[1]
REPOSITORY = PROJECT.parents[1]
RUNTIME = PROJECT / ".runtime"
INITIAL_RUNTIME = REPOSITORY / "initial_yumi/pick_place_single_arm/.runtime"
LEFT = json.loads((PROJECT / "config/left_cumotion_pipeline.json").read_text())
TASK = json.loads((PROJECT / "config/bimanual_pick_place.json").read_text())
JOINTS = ("1", "2", "7", "3", "4", "5", "6")


def rotation_vector(matrix):
    cosine = float(np.clip((np.trace(matrix) - 1.0) * 0.5, -1.0, 1.0))
    angle = float(np.arccos(cosine))
    skew = np.array((matrix[2, 1] - matrix[1, 2], matrix[0, 2] - matrix[2, 0], matrix[1, 0] - matrix[0, 1]))
    if angle < 1.0e-7:
        return 0.5 * skew
    return angle * skew / (2.0 * max(1.0e-8, np.sin(angle)))


def limits_for(suffix):
    root = ET.parse(INITIAL_RUNTIME / f"cumotion_yumi_{'left' if suffix == 'l' else 'right'}_arm/robot.urdf").getroot()
    rows = {}
    for joint in root.findall("joint"):
        name = joint.attrib.get("name", "")
        limit = joint.find("limit")
        if limit is not None and "lower" in limit.attrib:
            rows[name] = (float(limit.attrib["lower"]), float(limit.attrib["upper"]))
    return np.asarray([rows[f"yumi_joint_{number}_{suffix}"] for number in JOINTS], float)


def sync(solver, stage):
    base = stage.GetPrimAtPath("/yumi/world/yumi_base_link")
    matrix = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    translation = matrix.ExtractTranslation(); quaternion = matrix.ExtractRotationQuat(); imaginary = quaternion.GetImaginary()
    solver.set_robot_base_pose(
        np.asarray(translation, float),
        np.asarray((quaternion.GetReal(), imaginary[0], imaginary[1], imaginary[2]), float),
    )


def solve_dls(solver, frame, target_position, target_rotation, seed, limits, iterations=350):
    q = np.clip(np.radians(seed), limits[:, 0], limits[:, 1])
    best = None
    for _ in range(iterations):
        position, rotation = solver.compute_forward_kinematics(frame, q)
        position, rotation = np.asarray(position, float), np.asarray(rotation, float)
        pe = target_position - position
        oe = rotation_vector(target_rotation @ rotation.T)
        score = float(np.linalg.norm(pe) + 0.045 * np.linalg.norm(oe))
        if best is None or score < best[0]:
            best = (score, q.copy(), float(np.linalg.norm(pe)), float(np.linalg.norm(oe)))
        if best[2] < 0.0015 and best[3] < 0.08:
            break
        jacobian = np.zeros((6, 7)); epsilon = 1.0e-4
        for index in range(7):
            high, low = q.copy(), q.copy(); high[index] += epsilon; low[index] -= epsilon
            ph, rh = solver.compute_forward_kinematics(frame, high)
            pl, rl = solver.compute_forward_kinematics(frame, low)
            jacobian[:3, index] = (np.asarray(ph) - np.asarray(pl)) / (2 * epsilon)
            jacobian[3:, index] = rotation_vector(np.asarray(rh) @ np.asarray(rl).T) / (2 * epsilon)
        weighted = jacobian.copy(); weighted[3:] *= 0.045
        error = np.concatenate((pe, 0.045 * oe))
        delta = weighted.T @ np.linalg.solve(weighted @ weighted.T + 0.035**2 * np.eye(6), error)
        norm = np.linalg.norm(delta)
        if norm > 0.05: delta *= 0.05 / norm
        q = np.clip(q + delta, limits[:, 0], limits[:, 1])
    return {"pose_deg": np.degrees(best[1]).tolist(), "position_error_m": best[2], "orientation_error_rad": best[3], "score": best[0]}


stage = active_stage()
left_solver = LulaKinematicsSolver(str(INITIAL_RUNTIME / "yumi_lula_left_arm_descriptor.yaml"), str(INITIAL_RUNTIME / "cumotion_yumi_left_arm/robot.urdf"))
right_solver = LulaKinematicsSolver(str(INITIAL_RUNTIME / "yumi_lula_right_arm_descriptor.yaml"), str(INITIAL_RUNTIME / "cumotion_yumi_right_arm/robot.urdf"))
sync(left_solver, stage); sync(right_solver, stage)
right_limits = limits_for("r")

# The imported right gripper's physical finger-closing axis is rotated from
# its nominal TCP frame.  This calibrated TCP rotation makes the *physical*
# pad-center line vertical while retaining a front (+X) approach direction.
_RIGHT_PHYSICAL_GRASP_ROTATION_BASE = np.asarray(
    (
        (-0.06783565, -0.03047441, 0.99723098),
        (0.37858721, -0.92556216, -0.00253126),
        (0.92307640, 0.37736718, 0.07432333),
    ),
    float,
)
# Contact reports from the physical pads measured an 11.2-degree pitch error:
# one pad penetrated 1.03 mm while the opposite pad remained separated. Rotate
# the TCP about world Y so both pad faces are parallel to the chip's horizontal
# grasp faces, without changing the requested grasp midpoint.
_alignment_angle = np.radians(-11.2)
_c, _s = np.cos(_alignment_angle), np.sin(_alignment_angle)
_world_y_alignment = np.asarray(((_c, 0.0, _s), (0.0, 1.0, 0.0), (-_s, 0.0, _c)))
RIGHT_PHYSICAL_GRASP_ROTATION = _world_y_alignment @ _RIGHT_PHYSICAL_GRASP_ROTATION_BASE

# Locate both bins from the stage. Positive Y is the demonstrated left bin;
# the negative-Y receiver is the requested right bin.
bins = []
for prim in stage.Traverse():
    if "tn__Bin" not in str(prim.GetPath()) or not prim.IsA(UsdGeom.Xform): continue
    lo, hi = (np.asarray(v, float) for v in bounds_min_max(prim))
    if np.all(np.isfinite(lo)) and np.all(np.isfinite(hi)) and hi[0] - lo[0] > 0.1:
        bins.append({"path": str(prim.GetPath()), "center": ((lo + hi) / 2).tolist(), "minimum": lo.tolist(), "maximum": hi.tolist()})
bins = sorted(bins, key=lambda row: row["center"][1])
right_bin, left_bin = bins[0], bins[-1]

left_poses = LEFT["fixed_poses_deg"]
left_targets = {}
for name, pose in left_poses.items():
    if name in ("home", "home_clear"): continue
    position, rotation = left_solver.compute_forward_kinematics("gripper_l_tcp", np.radians(pose))
    left_targets[name] = (np.asarray(position, float), np.asarray(rotation, float))

source_names = ("approach_clear", "pregrasp", "grasp", "lift", "transport_clear")
drop_names = ("carry", "lowered_drop", "bin_clear")
right_home = np.asarray((30.0, -143.5, -90.0, 0.0, 0.0, 75.0, 90.0))
seed_bank = [right_home, np.asarray((89.4553, -44.4016, -127.1167, 13.8821, 221.7408, 45.3408, -18.9097))]
rng = np.random.default_rng(9232026)
for _ in range(60):
    seed_bank.append(np.degrees(rng.uniform(right_limits[:, 0], right_limits[:, 1])))

solutions = {"home": right_home.tolist(), "home_clear": (right_home + np.asarray((0, .5, 0, 0, 0, 0, 0))).tolist()}
details = {}; candidate_summaries = {}
preceding = right_home
for name in (*source_names, *drop_names):
    target_position, target_rotation = left_targets["carry" if name == "bin_clear" else name]
    if name in source_names:
        # The mirrored right fingers sit lower around the TCP than the verified
        # left fingers.  Raise the right TCP so its lower pad clears the fixture
        # floor and can close beneath the chip instead of being blocked by it.
        # Enforce the requested front approach with a vertical jaw axis.  The
        # former mirrored FK target tilted the right jaw enough that one finger
        # contacted a side face while the other contacted the top face.
        target_rotation = RIGHT_PHYSICAL_GRASP_ROTATION
        # Pull the wrist 3 mm toward the open front.  At the former target the
        # upper pad caught the chip's front face while the lower pad remained
        # 2.8 mm below contact; this offset centers the physical pads on the
        # upper/lower faces without moving the chip target.
        grasp_tcp = np.asarray((0.17675, -0.02750, 0.29500), float)
        target_position = grasp_tcp.copy()
        if name == "approach_clear": target_position += np.asarray((0.05, 0.0, 0.10))
        if name == "pregrasp":
            target_position[0] = grasp_tcp[0] + 0.050
        if name == "lift": target_position[2] += 0.110
        if name == "transport_clear": target_position[2] += 0.250
        if name == "pregrasp":
            # True front pregrasp: same height/orientation as the grasp and
            # only 50 mm back along X.  This keeps the final motion inside the
            # intentionally open front entry instead of cutting diagonally
            # through the casing from an elevated remote waypoint.
            target_position[0] = grasp_tcp[0] + 0.050
    if name in drop_names:
        target_position = target_position.copy()
        target_rotation = RIGHT_PHYSICAL_GRASP_ROTATION
        # The verified left trajectory targets the physical receiving-floor
        # center rather than the visual bin AABB center.
        verified_left_center = np.asarray((0.4504436, 0.1463090), float)
        target_position[0] += right_bin["center"][0] - verified_left_center[0]
        target_position[1] += right_bin["center"][1] - verified_left_center[1]
        if name == "carry": target_position[2] += 0.100
        if name == "bin_clear": target_position[2] += 0.220
    candidates = [solve_dls(right_solver, "gripper_r_tcp", target_position, target_rotation, seed, right_limits) for seed in [preceding, *seed_bank]]
    valid = [row for row in candidates if row["position_error_m"] < .006 and row["orientation_error_rad"] < .18]
    if not valid:
        raise RuntimeError(f"No right-arm IK solution for {name}; best={min(candidates, key=lambda row: row['score'])}")
    candidate_summaries[name] = sorted(valid, key=lambda row: row["score"])
    if name == "grasp":
        same_branch = [row for row in valid if row["pose_deg"][0] > 0 and row["pose_deg"][1] < -100 and row["pose_deg"][2] < 0 and abs(row["pose_deg"][4]) < 150]
        chosen = max(same_branch, key=lambda row: row["pose_deg"][1])
    else:
        chosen = min(valid, key=lambda row: np.linalg.norm(np.radians(row["pose_deg"]) - np.radians(preceding)))
    solutions[name] = chosen["pose_deg"]; details[name] = chosen; preceding = np.asarray(chosen["pose_deg"])

grasp_position, grasp_rotation = right_solver.compute_forward_kinematics(
    "gripper_r_tcp", np.radians(solutions["grasp"])
)
grasp_position, grasp_rotation = np.asarray(grasp_position, float), np.asarray(grasp_rotation, float)
chip_proxy_center = np.asarray((0.1325, -0.027993748, 0.297), float)
payload_center_tcp = grasp_rotation.T @ (chip_proxy_center - grasp_position)
# Resolve the extraction as a Cartesian ladder, not one joint-space chord.
# Equal endpoint orientations do not guarantee that joint interpolation keeps
# the gripper level between them; these 10 mm IK steps preserve the pinch.
vertical_lift_path = [solutions["grasp"]]
vertical_seed = np.asarray(solutions["grasp"], float)
for dz in np.linspace(0.01, 0.11, 11):
    row = solve_dls(
        right_solver, "gripper_r_tcp",
        np.asarray((0.17675, -0.02750, 0.29500 + dz), float),
        RIGHT_PHYSICAL_GRASP_ROTATION, vertical_seed, right_limits, iterations=500,
    )
    if row["position_error_m"] >= .004 or row["orientation_error_rad"] >= .12:
        raise RuntimeError(f"No Cartesian extraction IK at dz={dz:.3f}: {row}")
    vertical_seed = np.asarray(row["pose_deg"], float)
    vertical_lift_path.append(row["pose_deg"])
result = {"passed": True, "right_bin": right_bin, "left_bin": left_bin, "payload_center_tcp_m": payload_center_tcp.tolist(), "fixed_poses_deg": solutions, "vertical_lift_path_deg": vertical_lift_path, "ik_details": details, "candidate_summaries": candidate_summaries}
(RUNTIME / "right_task_endpoints.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
CONNECTOR_RESULT = {"accepted": True, "output": str(RUNTIME / "right_task_endpoints.json"), "right_bin": right_bin["path"]}
