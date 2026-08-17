"""Search the perception workspace for the farthest feasible pickup-pose pair."""

import asyncio
import builtins
import json
import math
from pathlib import Path

import omni.kit.app
import omni.timeline


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "pickup_reachability_dense_5mm.json"

old_task = getattr(builtins, "_yumi_pickup_extremes_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__pickup_extremes_search__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)
controller = builtins._yumi_final_autonomous_pick_place


async def search():
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(5):
        await app.next_update_async()

    feasible = []
    rejected = []
    # Deliberately exceed the calibrated camera workspace on every side.  This
    # stage only screens robot kinematics and collision safety; candidates on
    # its outer frontier are subsequently validated with the real RGB-D path.
    # Coarse global stage. A separate 5 mm refinement is applied around the
    # coarse feasible/infeasible frontier after this bounded search.
    xs = [round(0.250 + 0.010 * i, 3) for i in range(21)]
    ys = [round(-0.300 + 0.010 * i, 3) for i in range(27)]
    z = ns["GROUND_CUBE_Z"]
    for index, (x, y) in enumerate((x, y) for x in xs for y in ys):
        try:
            approach = ns["_solve_dls_tcp_pose_once"](
                [x, y, z + ns["MIN_VERTICAL_CLEARANCE_M"]],
                ns["LIFT_GRIPPER_BASE_ROT"], ns["RIGHT_READY"], "reachability_approach",
            )
            orientation_failures = []
            for orientation_label, rotation, tilt_deg, tilt_azimuth_deg in ns["adaptive_pick_rotations"]():
                if tilt_deg > 2.0:
                    continue
                try:
                    pick = ns["_solve_dls_tcp_pose_once"](
                        [x, y, z], rotation, approach["pose"],
                        f"reachability_pick_{orientation_label}")
                    lift = ns["_solve_dls_tcp_pose_once"](
                        [x, y, z + ns["MIN_VERTICAL_CLEARANCE_M"]], rotation,
                        pick["pose"], f"reachability_lift_{orientation_label}")
                    break
                except Exception as orientation_exc:
                    orientation_failures.append(str(orientation_exc)[:300])
            else:
                raise RuntimeError(f"adaptive_grasp_failed:{orientation_failures}")
            segments = [
                ("ready_to_approach", ns["RIGHT_READY"], approach["pose"]),
                ("approach_to_pick", approach["pose"], pick["pose"]),
                ("pick_to_lift", pick["pose"], lift["pose"]),
            ]
            tcp = ns["collision_preflight_joint_plan"](segments)
            links = ns["link_collision_preflight_joint_plan"](segments)
            if not tcp.allowed:
                raise RuntimeError(f"tcp_collision:{tcp.reason}")
            if not links.allowed:
                raise RuntimeError(f"link_collision:{links.reason}")
            feasible.append({
                "xy_m": [x, y],
                "approach_error_m": approach["position_error_m"],
                "pick_error_m": pick["position_error_m"],
                "lift_error_m": lift["position_error_m"],
                "orientation_label": orientation_label,
                "tilt_deg": tilt_deg,
                "tilt_azimuth_deg": tilt_azimuth_deg,
                "poses_deg": {
                    "approach": approach["pose"], "pick": pick["pose"], "lift": lift["pose"],
                },
            })
        except Exception as exc:
            rejected.append({"xy_m": [x, y], "reason": str(exc)[:500]})
        if index % 3 == 0:
            await app.next_update_async()

    best = None
    for first_index in range(len(feasible)):
        for second_index in range(first_index + 1, len(feasible)):
            a = feasible[first_index]["xy_m"]
            b = feasible[second_index]["xy_m"]
            distance = math.hypot(a[0] - b[0], a[1] - b[1])
            if best is None or distance > best["separation_m"]:
                best = {"point_a": feasible[first_index], "point_b": feasible[second_index], "separation_m": distance}

    OUT.write_text(json.dumps({
        "grid_step_m": 0.010,
        "search_x_m": [xs[0], xs[-1]],
        "search_y_m": [ys[0], ys[-1]],
        "candidate_count": len(xs) * len(ys),
        "feasible_count": len(feasible),
        "rejected_count": len(rejected),
        "farthest_pair": best,
        "feasible": feasible,
        "rejected": rejected,
    }, indent=2), encoding="utf-8")


builtins._yumi_pickup_extremes_task = asyncio.ensure_future(search())
