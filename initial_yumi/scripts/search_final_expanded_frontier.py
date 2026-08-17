"""Fine-grid IK/collision search beyond every edge of the final pickup polygon."""

import asyncio
import builtins
import json
import math
from pathlib import Path

import omni.kit.app
import omni.timeline


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "final_expanded_reachability_frontier.json"

old_task = getattr(builtins, "_yumi_final_frontier_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()

controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__final_frontier_search__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)


def convex_hull(points):
    points = sorted(set(tuple(point) for point in points))
    if len(points) <= 1:
        return [list(point) for point in points]
    def cross(origin, a, b):
        return (a[0] - origin[0]) * (b[1] - origin[1]) - (a[1] - origin[1]) * (b[0] - origin[0])
    lower = []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return [list(point) for point in lower[:-1] + upper[:-1]]


async def search():
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(6):
        await app.next_update_async()

    xs = [round(0.275 + 0.005 * index, 3) for index in range(27)]
    ys = [round(-0.235 + 0.005 * index, 3) for index in range(33)]
    feasible = []
    rejected = []
    z = ns["GROUND_CUBE_Z"]
    candidates = [(x, y) for x in xs for y in ys]
    for index, (x, y) in enumerate(candidates):
        try:
            approach = ns["solve_dls_tcp_pose"](
                [x, y, z + ns["MIN_VERTICAL_CLEARANCE_M"]],
                ns["LIFT_GRIPPER_BASE_ROT"], ns["RIGHT_READY"], "frontier_approach",
            )
            pick = ns["solve_dls_tcp_pose"](
                [x, y, z], ns["PICK_GRIPPER_BASE_ROT"], approach["pose"], "frontier_pick",
            )
            lift = ns["solve_dls_tcp_pose"](
                [x, y, z + ns["MIN_VERTICAL_CLEARANCE_M"]],
                ns["LIFT_GRIPPER_BASE_ROT"], pick["pose"], "frontier_lift",
            )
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
                "errors_m": [approach["position_error_m"], pick["position_error_m"], lift["position_error_m"]],
            })
        except Exception as exc:
            rejected.append({"xy_m": [x, y], "reason": str(exc)[:300]})
        if index % 2 == 0:
            await app.next_update_async()

    hull = convex_hull([item["xy_m"] for item in feasible])
    current = ns["QUALIFIED_PICKUP_POLYGON_XY"]
    centroid = [sum(p[axis] for p in current) / len(current) for axis in (0, 1)]
    ranked = sorted(feasible, key=lambda item: math.dist(item["xy_m"], centroid), reverse=True)
    OUT.write_text(json.dumps({
        "complete": True,
        "grid_step_m": 0.005,
        "search_x_m": [xs[0], xs[-1]],
        "search_y_m": [ys[0], ys[-1]],
        "candidate_count": len(candidates),
        "feasible_count": len(feasible),
        "rejected_count": len(rejected),
        "current_polygon_xy_m": current,
        "feasible_convex_hull_xy_m": hull,
        "farthest_from_current_centroid": ranked[:30],
        "feasible": feasible,
        "rejected": rejected,
    }, indent=2), encoding="utf-8")


builtins._yumi_final_frontier_task = asyncio.ensure_future(search())
