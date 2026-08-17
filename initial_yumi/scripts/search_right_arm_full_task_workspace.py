"""Coarse full-table sweep of complete right-arm pickup/place feasibility."""

import asyncio
import builtins
import json
from pathlib import Path

import omni.kit.app
import omni.timeline


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "right_arm_full_task_workspace_25mm.json"
old = getattr(builtins, "_yumi_right_full_task_sweep", None)
if old is not None and not old.done():
    old.cancel()

controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__right_full_task_sweep__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)


def solve_point(x, y):
    z = ns["GROUND_CUBE_Z"]
    clearance = ns["MIN_VERTICAL_CLEARANCE_M"]
    pick_target = [x, y, z]
    approach_target = [x, y, z + clearance]
    place_xy = ns["corrected_place_tcp_xy"](ns["PLACE_XY"])
    place_z = z + ns["TCP_CONTACT_SETTLE_OFFSET_M"]
    place_above_target = [place_xy[0], place_xy[1], place_z + clearance]
    place_target = [place_xy[0], place_xy[1], place_z]
    try:
        approach = ns["solve_dls_tcp_pose"](
            approach_target, ns["LIFT_GRIPPER_BASE_ROT"], ns["RIGHT_READY"], "sweep_approach"
        )
    except Exception as exc:
        return {"xy_m": [x,y], "feasible": False, "stage": "approach", "reason": str(exc)[:280]}

    orientation_errors = []
    # Upright plus the larger tilts that actually expanded the measured frontier.
    orientations = [item for item in ns["adaptive_pick_rotations"]() if item[2] in (0.0, 4.0, 6.0)]
    for label, rotation, tilt, azimuth in orientations:
        try:
            pick = ns["solve_dls_tcp_pose"](pick_target, rotation, approach["pose"], f"sweep_pick_{label}")
            lift = ns["solve_dls_tcp_pose"](approach_target, rotation, pick["pose"], f"sweep_lift_{label}")
            place_above = ns["solve_dls_tcp_pose"](
                place_above_target, ns["PLACE_GRIPPER_BASE_ROT"], lift["pose"], "sweep_place_above"
            )
            place = ns["solve_dls_tcp_pose"](
                place_target, ns["PLACE_GRIPPER_BASE_ROT"], place_above["pose"], "sweep_place"
            )
            segments = [
                ("ready_to_approach", ns["RIGHT_READY"], approach["pose"]),
                ("approach_to_pick", approach["pose"], pick["pose"]),
                ("pick_to_lift", pick["pose"], lift["pose"]),
                ("loaded_transport", lift["pose"], place_above["pose"]),
                ("place_descent", place_above["pose"], place["pose"]),
            ]
            tcp = ns["collision_preflight_joint_plan"](segments)
            links = ns["link_collision_preflight_joint_plan"](segments)
            if not tcp.allowed:
                raise RuntimeError(f"tcp_collision:{tcp.reason}")
            if not links.allowed:
                raise RuntimeError(f"link_collision:{links.reason}")
            return {
                "xy_m": [x,y], "feasible": True, "orientation": label,
                "tilt_deg": tilt, "azimuth_deg": azimuth,
                "errors_m": {
                    "approach": approach["position_error_m"], "pick": pick["position_error_m"],
                    "lift": lift["position_error_m"], "place": place["position_error_m"],
                },
            }
        except Exception as exc:
            orientation_errors.append({"orientation": label, "reason": str(exc)[:180]})
    return {"xy_m": [x,y], "feasible": False, "stage": "grasp_or_task", "errors": orientation_errors}


async def sweep():
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(5):
        await app.next_update_async()
    step = 0.025
    xs = [round(-0.300 + step*i,3) for i in range(39)]  # through +0.65
    ys = [round(-0.600 + step*i,3) for i in range(39)]  # through +0.35
    results = []
    for index, (x,y) in enumerate((x,y) for y in ys for x in xs):
        results.append(solve_point(x,y))
        if index % 2 == 0:
            OUT.write_text(json.dumps({
                "complete": False, "grid_step_m": step, "tested": len(results), "results": results,
            }, indent=2), encoding="utf-8")
            await app.next_update_async()
    feasible = [item for item in results if item["feasible"]]
    OUT.write_text(json.dumps({
        "complete": True, "grid_step_m": step, "search_x_m": [xs[0],xs[-1]],
        "search_y_m": [ys[0],ys[-1]], "candidate_count": len(results),
        "feasible_count": len(feasible), "feasible": feasible, "results": results,
        "interpretation": "right-arm complete IK/collision task screen; physical qualification still required",
    }, indent=2), encoding="utf-8")


builtins._yumi_right_full_task_sweep = asyncio.ensure_future(sweep())
