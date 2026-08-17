"""Search non-upright but centred grasp poses for former failure case 1."""
import asyncio
import builtins
import json
import math
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.timeline

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tilted_case1_search.json"
old = getattr(builtins, "_yumi_tilted_case1_task", None)
if old is not None and not old.done():
    old.cancel()
controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__tilted_case1_search__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)


def axis_angle(axis, angle_rad):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    c, s, t = math.cos(angle_rad), math.sin(angle_rad), 1.0 - math.cos(angle_rad)
    return np.array([
        [t*x*x+c, t*x*y-s*z, t*x*z+s*y],
        [t*x*y+s*z, t*y*y+c, t*y*z-s*x],
        [t*x*z-s*y, t*y*z+s*x, t*z*z+c],
    ], dtype=float)


async def search():
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(5):
        await app.next_update_async()
    xy = [0.290, -0.250]
    z = float(ns["GROUND_CUBE_Z"])
    approach_target = [xy[0], xy[1], z + ns["MIN_VERTICAL_CLEARANCE_M"]]
    approach = ns["solve_dls_tcp_pose"](
        approach_target, ns["LIFT_GRIPPER_BASE_ROT"], ns["RIGHT_READY"], "tilt_search_approach")
    feasible, rejected = [], []
    tested = 0
    base_rotation = np.asarray(ns["PICK_GRIPPER_BASE_ROT"], dtype=float)
    for angle_deg in (2, 4, 6, 8, 10, 12, 15):
        for azimuth_deg in range(0, 360, 45):
            tested += 1
            azimuth = math.radians(azimuth_deg)
            # Horizontal world-axis: choosing its azimuth selects the direction
            # in which the tool's vertical axis leans.
            axis = [math.cos(azimuth), math.sin(azimuth), 0.0]
            rotation = (axis_angle(axis, math.radians(angle_deg)) @ base_rotation).tolist()
            try:
                contact = ns["solve_dls_tcp_pose"](
                    [xy[0], xy[1], z], rotation, approach["pose"],
                    f"tilted_contact_{angle_deg}_{azimuth_deg}")
                lift_target = [xy[0], xy[1], z + ns["MIN_VERTICAL_CLEARANCE_M"]]
                lift = ns["solve_dls_tcp_pose"](
                    lift_target, rotation, contact["pose"],
                    f"tilted_lift_{angle_deg}_{azimuth_deg}")
                segments = [
                    ("ready_to_approach", ns["RIGHT_READY"], approach["pose"]),
                    ("approach_to_tilted_contact", approach["pose"], contact["pose"]),
                    ("tilted_contact_to_lift", contact["pose"], lift["pose"]),
                ]
                tcp = ns["collision_preflight_joint_plan"](segments)
                links = ns["link_collision_preflight_joint_plan"](segments)
                if not tcp.allowed or not links.allowed:
                    raise RuntimeError(f"collision:{tcp.reason}/{links.reason}")
                feasible.append({
                    "angle_deg": angle_deg, "azimuth_deg": azimuth_deg,
                    "contact_error_m": contact["position_error_m"],
                    "contact_orientation_error_rad": contact["orientation_error_rad"],
                    "lift_error_m": lift["position_error_m"],
                    "rotation": rotation, "approach_pose_deg": approach["pose"],
                    "contact_pose_deg": contact["pose"], "lift_pose_deg": lift["pose"],
                    "tcp_preflight": tcp.model_dump(), "link_preflight": links.model_dump(),
                })
            except Exception as exc:
                rejected.append({"angle_deg": angle_deg, "azimuth_deg": azimuth_deg,
                                 "reason": str(exc)[:1000]})
            OUT.write_text(json.dumps({"complete": False, "tested": tested,
                "feasible": feasible, "rejected": rejected}, indent=2), encoding="utf-8")
            await app.next_update_async()
    feasible.sort(key=lambda item: (item["angle_deg"], item["contact_error_m"] + item["lift_error_m"]))
    OUT.write_text(json.dumps({"complete": True, "tested": tested,
        "feasible_count": len(feasible), "best": feasible[0] if feasible else None,
        "feasible": feasible, "rejected": rejected}, indent=2), encoding="utf-8")


builtins._yumi_tilted_case1_task = asyncio.ensure_future(search())
