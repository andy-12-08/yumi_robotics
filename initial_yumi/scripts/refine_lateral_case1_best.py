"""Full multi-start refinement of the best lateral path for failure case 1."""
import asyncio
import builtins
import json
import math
from pathlib import Path
import omni.kit.app
import omni.timeline

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "lateral_case1_best_refinement.json"
controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__lateral_case1_refinement__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)


async def refine():
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(5):
        await app.next_update_async()
    center = [0.290, -0.250]
    contact_z = float(ns["GROUND_CUBE_Z"])
    unit = math.sqrt(0.5)
    lateral = [center[0] + 0.020 * unit, center[1] + 0.020 * unit]
    poses = []
    targets = []
    try:
        target = [lateral[0], lateral[1], contact_z + ns["MIN_VERTICAL_CLEARANCE_M"]]
        solved = ns["solve_dls_tcp_pose"](target, ns["LIFT_GRIPPER_BASE_ROT"], ns["RIGHT_READY"], "refine_approach")
        seed = list(solved["pose"]); poses.append(seed); targets.append(target)
        z = contact_z + ns["MIN_VERTICAL_CLEARANCE_M"] - 0.005
        while z > contact_z + 0.010 + 1e-6:
            target = [lateral[0], lateral[1], z]
            solved = ns["solve_dls_tcp_pose"](target, ns["PICK_GRIPPER_BASE_ROT"], seed, "refine_lateral_descent")
            seed = list(solved["pose"]); poses.append(seed); targets.append(target); z -= 0.005
        target = [center[0], center[1], contact_z + 0.010]
        solved = ns["solve_dls_tcp_pose"](target, ns["PICK_GRIPPER_BASE_ROT"], seed, "refine_merge_center")
        seed = list(solved["pose"]); poses.append(seed); targets.append(target)
        target = [center[0], center[1], contact_z + 0.005]
        solved = ns["solve_dls_tcp_pose"](target, ns["PICK_GRIPPER_BASE_ROT"], seed, "refine_center_5mm")
        seed = list(solved["pose"]); poses.append(seed); targets.append(target)
        target = [center[0], center[1], contact_z]
        contact = ns["solve_dls_tcp_pose"](target, ns["PICK_GRIPPER_BASE_ROT"], seed, "refine_contact")
        poses.append(list(contact["pose"])); targets.append(target)
        segments = [(f"segment_{i}", a, b) for i, (a, b) in enumerate(zip([ns["RIGHT_READY"]] + poses[:-1], poses), 1)]
        tcp = ns["collision_preflight_joint_plan"](segments)
        links = ns["link_collision_preflight_joint_plan"](segments)
        result = {"complete": True, "feasible": bool(tcp.allowed and links.allowed),
                  "lateral_xy_m": lateral, "merge_height_m": 0.010,
                  "contact_error_m": contact["position_error_m"],
                  "contact_orientation_error_rad": contact["orientation_error_rad"],
                  "tcp_preflight": tcp.model_dump(), "link_preflight": links.model_dump(),
                  "targets_m": targets, "poses_deg": poses}
    except Exception as exc:
        result = {"complete": True, "feasible": False, "lateral_xy_m": lateral,
                  "merge_height_m": 0.010, "failure_reason": str(exc)}
    OUT.write_text(json.dumps(result, indent=2), encoding="utf-8")


builtins._yumi_lateral_case1_refine_task = asyncio.ensure_future(refine())
