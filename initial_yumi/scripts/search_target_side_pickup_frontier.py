"""Screen the 5 mm band between the qualified pickup boundary and place target."""

import asyncio
import builtins
import json
from pathlib import Path

import omni.kit.app
import omni.timeline


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "target_side_pickup_frontier.json"

old_task = getattr(builtins, "_yumi_target_side_frontier_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__target_side_frontier_search__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)


def solve_candidate(x, y):
    z = ns["GROUND_CUBE_Z"]
    pick_target = [x, y, z]
    approach_target = [x, y, z + ns["MIN_VERTICAL_CLEARANCE_M"]]
    approach = ns["solve_dls_tcp_pose"](
        approach_target, ns["LIFT_GRIPPER_BASE_ROT"], ns["RIGHT_READY"], "target_band_approach"
    )
    errors = []
    for label, rotation, tilt_deg, azimuth_deg in ns["adaptive_pick_rotations"]():
        try:
            solutions = []
            seed = list(approach["pose"])
            waypoint_z = approach_target[2] - 0.005
            index = 0
            while waypoint_z > z + 1e-6:
                index += 1
                target = [x, y, waypoint_z]
                try:
                    solved = ns["_solve_dls_tcp_pose_once"](
                        target, rotation, seed, f"{label}_band_descent_{index}"
                    )
                except Exception:
                    solved = ns["solve_dls_tcp_pose"](
                        target, rotation, seed, f"{label}_band_descent_{index}_recovery"
                    )
                seed = list(solved["pose"])
                solutions.append(solved)
                waypoint_z -= 0.005
            pick = ns["solve_dls_tcp_pose"](pick_target, rotation, seed, f"band_pick_{label}")
            lift = ns["solve_dls_tcp_pose"](approach_target, rotation, pick["pose"], f"band_lift_{label}")
            path = [approach["pose"]] + [item["pose"] for item in solutions] + [pick["pose"], lift["pose"]]
            segments = [(f"segment_{i}", path[i], path[i + 1]) for i in range(len(path) - 1)]
            tcp = ns["collision_preflight_joint_plan"](segments)
            links = ns["link_collision_preflight_joint_plan"](segments)
            if not tcp.allowed:
                raise RuntimeError(f"tcp_collision:{tcp.reason}")
            if not links.allowed:
                raise RuntimeError(f"link_collision:{links.reason}")
            return {
                "xy_m": [x, y], "feasible": True, "orientation": label,
                "tilt_deg": tilt_deg, "azimuth_deg": azimuth_deg,
                "position_errors_m": [approach["position_error_m"], pick["position_error_m"], lift["position_error_m"]],
            }
        except Exception as exc:
            errors.append({"orientation": label, "reason": str(exc)[:240]})
    return {"xy_m": [x, y], "feasible": False, "errors": errors}


async def search():
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(6):
        await app.next_update_async()
    xs = [round(0.340 + 0.005 * i, 3) for i in range(11)]
    ys = [round(-0.090 + 0.005 * i, 3) for i in range(7)]
    results = []
    for index, (x, y) in enumerate((x, y) for y in ys for x in xs):
        results.append(solve_candidate(x, y))
        OUT.write_text(json.dumps({
            "complete": False, "grid_step_m": 0.005, "tested": len(results), "results": results,
        }, indent=2), encoding="utf-8")
        if index % 2 == 0:
            await app.next_update_async()
    feasible = [item for item in results if item["feasible"]]
    OUT.write_text(json.dumps({
        "complete": True, "grid_step_m": 0.005,
        "search_x_m": [xs[0], xs[-1]], "search_y_m": [ys[0], ys[-1]],
        "candidate_count": len(results), "feasible_count": len(feasible),
        "feasible": feasible, "results": results,
    }, indent=2), encoding="utf-8")


builtins._yumi_target_side_frontier_task = asyncio.ensure_future(search())
