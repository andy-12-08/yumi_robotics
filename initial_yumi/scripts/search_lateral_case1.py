"""Search upright lateral pre-alignment paths for former failure case 1."""

import asyncio
import builtins
import json
import math
from pathlib import Path

import omni.kit.app
import omni.timeline


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "lateral_case1_search.json"
old_task = getattr(builtins, "_yumi_lateral_case1_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__lateral_case1_search__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)


def solve_once(target, rotation, seed, label):
    solved = ns["_solve_dls_tcp_pose_once"](target, rotation, seed, label)
    solved["seed_source"] = "preceding_lateral_waypoint"
    return solved


async def search():
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(5):
        await app.next_update_async()

    center = [0.290, -0.250]
    contact_z = float(ns["GROUND_CUBE_Z"])
    clearance = float(ns["MIN_VERTICAL_CLEARANCE_M"])
    directions = [(1, 0), (-1, 0), (0, 1), (0, -1),
                  (math.sqrt(0.5), math.sqrt(0.5)),
                  (math.sqrt(0.5), -math.sqrt(0.5)),
                  (-math.sqrt(0.5), math.sqrt(0.5)),
                  (-math.sqrt(0.5), -math.sqrt(0.5))]
    candidates = []
    rejected = []
    index = 0
    for radius in (0.010, 0.020, 0.030):
        for dx_unit, dy_unit in directions:
            lateral = [center[0] + radius * dx_unit, center[1] + radius * dy_unit]
            for merge_height in (0.060, 0.040, 0.020, 0.010):
                index += 1
                poses = []
                targets = []
                try:
                    approach_target = [lateral[0], lateral[1], contact_z + clearance]
                    approach = ns["solve_dls_tcp_pose"](
                        approach_target, ns["LIFT_GRIPPER_BASE_ROT"], ns["RIGHT_READY"],
                        f"lateral_{index}_approach",
                    )
                    poses.append(list(approach["pose"]))
                    targets.append(approach_target)
                    seed = list(approach["pose"])
                    z = contact_z + clearance - 0.005
                    lateral_stop = contact_z + merge_height
                    while z > lateral_stop + 1e-6:
                        target = [lateral[0], lateral[1], z]
                        solved = solve_once(target, ns["PICK_GRIPPER_BASE_ROT"], seed,
                                            f"lateral_{index}_descent")
                        seed = list(solved["pose"])
                        poses.append(seed)
                        targets.append(target)
                        z -= 0.005
                    merge_target = [center[0], center[1], lateral_stop]
                    merged = ns["solve_dls_tcp_pose"](
                        merge_target, ns["PICK_GRIPPER_BASE_ROT"], seed,
                        f"lateral_{index}_merge",
                    )
                    seed = list(merged["pose"])
                    poses.append(seed)
                    targets.append(merge_target)
                    z = lateral_stop - 0.005
                    while z > contact_z + 1e-6:
                        target = [center[0], center[1], z]
                        solved = solve_once(target, ns["PICK_GRIPPER_BASE_ROT"], seed,
                                            f"lateral_{index}_centered_descent")
                        seed = list(solved["pose"])
                        poses.append(seed)
                        targets.append(target)
                        z -= 0.005
                    contact = ns["solve_dls_tcp_pose"](
                        [center[0], center[1], contact_z], ns["PICK_GRIPPER_BASE_ROT"], seed,
                        f"lateral_{index}_contact",
                    )
                    poses.append(list(contact["pose"]))
                    targets.append([center[0], center[1], contact_z])
                    segments = [(f"segment_{i}", a, b) for i, (a, b) in enumerate(
                        zip([ns["RIGHT_READY"]] + poses[:-1], poses), 1)]
                    tcp = ns["collision_preflight_joint_plan"](segments)
                    links = ns["link_collision_preflight_joint_plan"](segments)
                    if not tcp.allowed or not links.allowed:
                        raise RuntimeError(f"collision:{tcp.reason}/{links.reason}")
                    candidates.append({
                        "radius_m": radius, "direction": [dx_unit, dy_unit],
                        "lateral_xy_m": lateral, "merge_height_m": merge_height,
                        "contact_error_m": contact["position_error_m"],
                        "contact_orientation_error_rad": contact["orientation_error_rad"],
                        "poses_deg": poses, "targets_m": targets,
                    })
                except Exception as exc:
                    rejected.append({"radius_m": radius, "direction": [dx_unit, dy_unit],
                                     "merge_height_m": merge_height, "reason": str(exc)[:900]})
                OUT.write_text(json.dumps({"complete": False, "tested": index,
                    "feasible": candidates, "rejected": rejected}, indent=2), encoding="utf-8")
                await app.next_update_async()

    OUT.write_text(json.dumps({"complete": True, "tested": index,
        "feasible_count": len(candidates), "feasible": candidates,
        "rejected": rejected}, indent=2), encoding="utf-8")


builtins._yumi_lateral_case1_task = asyncio.ensure_future(search())
