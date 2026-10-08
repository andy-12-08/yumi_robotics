"""Explore collision-free, fixed-orientation extraction paths for the loaded right arm."""
import importlib, json, sys
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver
from pxr import Usd, UsdGeom

S = Path(__file__).resolve().parent
if str(S) not in sys.path:
    sys.path.insert(0, str(S))
for name in tuple(sys.modules):
    if name == "cumotion_pipeline" or name.startswith("cumotion_pipeline."):
        del sys.modules[name]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend, joint_length
from cumotion_pipeline.world import PlanningWorldFactory

PROJECT = S.parent
REPO = PROJECT.parents[1]
INITIAL_RUNTIME = REPO / "initial_yumi/pick_place_single_arm/.runtime"
JOINTS = ("1", "2", "7", "3", "4", "5", "6")
TCP0 = np.asarray((0.17675, -0.02750, 0.29500), float)
ROTATION = np.asarray((
    (-0.06783565, -0.03047441, 0.99723098),
    (0.37858721, -0.92556216, -0.00253126),
    (0.92307640, 0.37736718, 0.07432333),
), float)


def rotation_vector(matrix):
    cosine = float(np.clip((np.trace(matrix) - 1.0) * .5, -1.0, 1.0))
    angle = float(np.arccos(cosine))
    skew = np.asarray((matrix[2, 1]-matrix[1, 2], matrix[0, 2]-matrix[2, 0], matrix[1, 0]-matrix[0, 1]))
    return .5 * skew if angle < 1e-7 else angle * skew / (2 * max(1e-8, np.sin(angle)))


def limits():
    root = ET.parse(INITIAL_RUNTIME / "cumotion_yumi_right_arm/robot.urdf").getroot()
    values = {}
    for joint in root.findall("joint"):
        limit = joint.find("limit")
        if limit is not None and "lower" in limit.attrib:
            values[joint.attrib["name"]] = (float(limit.attrib["lower"]), float(limit.attrib["upper"]))
    return np.asarray([values[f"yumi_joint_{number}_r"] for number in JOINTS], float)


def solve(solver, target, seed, bounds, iterations=500, target_rotation=ROTATION):
    q = np.clip(np.radians(seed), bounds[:, 0], bounds[:, 1])
    best = None
    for _ in range(iterations):
        position, rotation = solver.compute_forward_kinematics("gripper_r_tcp", q)
        pe = target - np.asarray(position, float)
        oe = rotation_vector(target_rotation @ np.asarray(rotation, float).T)
        score = float(np.linalg.norm(pe) + .045*np.linalg.norm(oe))
        if best is None or score < best[0]:
            best = (score, q.copy(), float(np.linalg.norm(pe)), float(np.linalg.norm(oe)))
        if best[2] < .0015 and best[3] < .08:
            break
        jacobian = np.zeros((6, 7)); eps = 1e-4
        for i in range(7):
            high, low = q.copy(), q.copy(); high[i] += eps; low[i] -= eps
            ph, rh = solver.compute_forward_kinematics("gripper_r_tcp", high)
            pl, rl = solver.compute_forward_kinematics("gripper_r_tcp", low)
            jacobian[:3, i] = (np.asarray(ph)-np.asarray(pl))/(2*eps)
            jacobian[3:, i] = rotation_vector(np.asarray(rh) @ np.asarray(rl).T)/(2*eps)
        weighted = jacobian.copy(); weighted[3:] *= .045
        delta = weighted.T @ np.linalg.solve(weighted @ weighted.T + .035**2*np.eye(6), np.r_[pe, .045*oe])
        if np.linalg.norm(delta) > .05:
            delta *= .05/np.linalg.norm(delta)
        q = np.clip(q + delta, bounds[:, 0], bounds[:, 1])
    return np.degrees(best[1]), best[2], best[3]


stage = active_stage()
solver = LulaKinematicsSolver(
    str(INITIAL_RUNTIME / "yumi_lula_right_arm_descriptor.yaml"),
    str(INITIAL_RUNTIME / "cumotion_yumi_right_arm/robot.urdf"),
)
base = stage.GetPrimAtPath("/yumi/world/yumi_base_link")
matrix = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
translation = matrix.ExtractTranslation(); quat = matrix.ExtractRotationQuat(); imag = quat.GetImaginary()
solver.set_robot_base_pose(np.asarray(translation), np.asarray((quat.GetReal(), imag[0], imag[1], imag[2])))

settings = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
settings["max_graph_iterations"] = 5000
task = load_config(PROJECT / "config/bimanual_pick_place.json")
ik = json.loads((PROJECT / ".runtime/right_task_endpoints.json").read_text())
backend = CumotionBackend(RobotAssetFactory(REPO, PROJECT/".runtime", settings).build("loaded"), PlanningWorldFactory(stage, task, settings), settings)
start = np.asarray(ik["vertical_lift_path_deg"][1], float)

# Millimetre offsets from the grasp TCP.  Every schedule first lifts 10 mm,
# withdraws through the open +X front, and only then gains transport height.
schedules = []
for y_mm in (90,):
    for rise_mm in (10,):
        offsets = [(0, 0, 10)]
        offsets += [(x, y_mm*x/60.0, 10 + (rise_mm-10)*x/60.0) for x in (10, 20, 30, 40, 50, 60)]
        # The first sweep established that x=60/z=40 mm is valid but rising
        # there is not. Continue withdrawing before attempting the high lift.
        offsets += [(x, y_mm, 40) for x in (80, 100, 120, 140)]
        offsets += [(140, y_mm, z) for z in (70, 110)]
        offsets += [(x, y_mm, 110) for x in (160, 180, 200, 220)]
        offsets += [(220, y_mm, 140)]
        schedules.append({"y_mm": y_mm, "rise_mm": rise_mm, "offsets_mm": offsets})

tiny = np.asarray((1e-4, 0, 0, 0, 0, 0, 0), float)
results = []
for schedule in schedules:
    seed = start.copy(); poses = []; valid = True; reason = None; paths = []
    for offset in schedule["offsets_mm"]:
        target = TCP0 + np.asarray(offset, float)/1000.0
        pose, pe, oe = solve(solver, target, seed, limits())
        if pe >= .004 or oe >= .12:
            valid = False; reason = f"ik pe={pe:.6f} oe={oe:.6f}"; break
        q = np.radians(pose)
        if backend.graph.plan_to_cspace_target(q, q+tiny) is None:
            valid = False; reason = "endpoint_collision"; break
        edge = backend.graph.plan_to_cspace_target(np.radians(seed), q)
        if edge is None:
            valid = False; reason = "edge_collision"; break
        raw = np.asarray(edge.get_waypoints().numpy(), float)
        direct = float(np.linalg.norm(q-np.radians(seed)))
        cost = joint_length(raw)
        if cost > max(.12, 1.35*direct):
            valid = False; reason = f"edge_detour cost={cost:.4f} direct={direct:.4f}"; break
        paths.append(np.degrees(raw).tolist()); poses.append(pose.tolist()); seed = pose
    bridge = None
    bridge_attempts = []
    if valid:
        # Preserve this elbow branch all the way to the fixed Cartesian drop
        # pose instead of forcing a transition to a disconnected old IK branch.
        drop_position, _ = solver.compute_forward_kinematics(
            "gripper_r_tcp", np.radians(ik["fixed_poses_deg"]["lowered_drop"]))
        drop_position = np.asarray(drop_position, float)
        current_position = TCP0 + np.asarray(schedule["offsets_mm"][-1], float)/1000.0
        above = drop_position.copy(); above[2] = current_position[2]
        def axis_rotation(axis, angle):
            axis=np.asarray(axis,float);axis/=np.linalg.norm(axis);x,y,z=axis;c=np.cos(angle);s=np.sin(angle);v=1-c
            return np.asarray(((x*x*v+c,x*y*v-z*s,x*z*v+y*s),(y*x*v+z*s,y*y*v+c,y*z*v-x*s),(z*x*v-y*s,z*y*v+x*s,z*z*v+c)))
        primary=axis_rotation((1,0,0),np.radians(50))
        mid=current_position+.72*(above-current_position)
        for axis_name,axis in (("y",(0,1,0)),):
          for angle_deg in (-20,):
            trial_seed=np.asarray(seed,float);cartesian=[];cart_cost=0.0;failed=None
            rotations=[axis_rotation((1,0,0),np.radians(a))@ROTATION for a in np.linspace(0,50,6)[1:]]
            positions=[current_position]*len(rotations)
            route=[current_position+t*(mid-current_position) for t in np.linspace(0,1,19)[1:]]
            positions += route
            rotations += [primary@ROTATION]*len(route)
            secondary=[axis_rotation(axis,np.radians(a))@primary@ROTATION for a in np.linspace(0,angle_deg,6)[1:]]
            positions += [mid]*len(secondary);rotations += secondary
            combined=axis_rotation(axis,np.radians(angle_deg))@primary
            route2=[mid+t*(above-mid) for t in np.linspace(0,1,13)[1:]]
            positions += route2;rotations += [combined@ROTATION]*len(route2)
            positions += [above]*5
            rotations += [axis_rotation(axis,np.radians(angle_deg))@axis_rotation((1,0,0),np.radians(a))@ROTATION for a in np.linspace(50,0,6)[1:]]
            positions += [above]*5
            rotations += [axis_rotation(axis,np.radians(a))@ROTATION for a in np.linspace(angle_deg,0,6)[1:]]
            positions += [above+t*(drop_position-above) for t in np.linspace(0,1,13)[1:]]
            rotations += [ROTATION]*12
            for target_index,(target,target_rot) in enumerate(zip(positions,rotations)):
                pose, pe, oe = solve(solver, target, trial_seed, limits(), target_rotation=target_rot)
                q=np.radians(pose)
                if pe>=.004 or oe>=.12 or backend.graph.plan_to_cspace_target(q,q+tiny) is None:
                    failed={"target_index":target_index,"reason":"ik_or_endpoint"};break
                edge_path=backend.graph.plan_to_cspace_target(np.radians(trial_seed),q)
                if edge_path is None:failed={"target_index":target_index,"reason":"edge"};break
                raw=np.asarray(edge_path.get_waypoints().numpy(),float);direct=float(np.linalg.norm(q-np.radians(trial_seed)))
                if joint_length(raw)>max(.12,1.35*direct):failed={"target_index":target_index,"reason":"detour"};break
                cartesian.append(pose.tolist());cart_cost+=joint_length(raw);trial_seed=pose
            bridge_attempts.append({"axis":axis_name,"angle_deg":angle_deg,**(failed or {"reason":"passed"})})
            if failed is None:
                bridge={"kind":"two_stage_tilted_cartesian_drop","axis":axis_name,"angle_deg":angle_deg,
                        "drop_pose_deg":cartesian[-1],"samples_deg":cartesian,"cost_rad":cart_cost};break
          if bridge is not None:break
        if bridge is None:
            valid = False; reason = "no_same_branch_drop_path"
    extraction_cost = sum(joint_length(np.radians(p)) for p in paths) if paths else 0.0
    results.append({**schedule, "passed": valid, "reason": reason, "poses_deg": poses,
                    "bridge": bridge, "bridge_attempts": bridge_attempts,
                    "cost_rad": extraction_cost + (bridge["cost_rad"] if bridge else 0.0) if valid else None})

passed = sorted((row for row in results if row["passed"]), key=lambda row: row["cost_rad"])
out = {"passed": bool(passed), "best": passed[0] if passed else None, "tested": results}
(PROJECT / ".runtime/right_loaded_clearance_search.json").write_text(json.dumps(out, indent=2))
CONNECTOR_RESULT = {"accepted": True, "passed": out["passed"], "valid_count": len(passed),
                    "best": None if not passed else {k:v for k,v in passed[0].items() if k != "poses_deg"}}
