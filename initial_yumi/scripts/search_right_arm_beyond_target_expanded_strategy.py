"""Search at/above the place target using broad, placement-seeded grasp strategies."""

import asyncio
import builtins
import json
import math
from pathlib import Path

import omni.kit.app
import omni.timeline


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "right_arm_beyond_target_expanded_strategy_10mm.json"
old = getattr(builtins, "_yumi_beyond_target_expanded_search", None)
if old is not None and not old.done():
    old.cancel()

controller = ROOT / "scripts" / "final_autonomous_pick_place.py"
ns = {"__file__": str(controller), "__name__": "__beyond_target_expanded_search__"}
exec(compile(controller.read_text(encoding="utf-8"), str(controller), "exec"), ns)


def rotations():
    base = ns["np"].asarray(ns["PICK_GRIPPER_BASE_ROT"], dtype=float)
    yield "upright", base.tolist(), 0.0, 0.0
    for tilt in range(2, 22, 2):
        for azimuth_index in range(16):
            azimuth = 22.5 * azimuth_index
            a = math.radians(azimuth)
            axis = [math.cos(a), math.sin(a), 0.0]
            rotation = (ns["_axis_angle_rotation"](axis, math.radians(tilt)) @ base).tolist()
            yield f"tilt_{tilt}deg_{azimuth}az", rotation, float(tilt), float(azimuth)


ROTATIONS = list(rotations())


async def solve_point(x, y, place_above, place):
    z = ns["GROUND_CUBE_Z"]
    clearance = ns["MIN_VERTICAL_CLEARANCE_M"]
    pick_target = [x, y, z]
    approach_target = [x, y, z + clearance]
    failures = []
    for label, rotation, tilt, azimuth in ROTATIONS:
        try:
            # Placement pose is intentionally the primary seed; solve_dls also
            # adds home, midpoint, and redundant-joint basin seeds.
            approach = ns["solve_dls_tcp_pose"](
                approach_target, rotation, place["pose"], f"beyond_approach_{label}"
            )
            try:
                pick = ns["_solve_dls_tcp_pose_once"](
                    pick_target, rotation, approach["pose"], f"beyond_pick_{label}"
                )
            except Exception:
                seed = list(approach["pose"])
                waypoint_z = approach_target[2] - 0.005
                while waypoint_z > z + 1e-6:
                    waypoint = [x, y, waypoint_z]
                    solved = ns["solve_dls_tcp_pose"](
                        waypoint, rotation, seed, f"beyond_descent_{label}"
                    )
                    seed = list(solved["pose"])
                    waypoint_z -= 0.005
                pick = ns["solve_dls_tcp_pose"](
                    pick_target, rotation, seed, f"beyond_pick_recovery_{label}"
                )
            lift = ns["solve_dls_tcp_pose"](
                approach_target, rotation, pick["pose"], f"beyond_lift_{label}"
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
            return {"xy_m": [x, y], "feasible": True, "orientation": label,
                    "tilt_deg": tilt, "azimuth_deg": azimuth,
                    "errors_m": {"approach": approach["position_error_m"],
                                 "pick": pick["position_error_m"],
                                 "lift": lift["position_error_m"],
                                 "place": place["position_error_m"]}}
        except Exception as exc:
            failures.append({"orientation": label, "reason": str(exc)[:160]})
            # Keep the file bridge and UI responsive during exhaustive rejects.
            await omni.kit.app.get_app().next_update_async()
    return {"xy_m": [x, y], "feasible": False, "errors": failures}


async def search():
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(5):
        await app.next_update_async()
    z = ns["GROUND_CUBE_Z"] + ns["TCP_CONTACT_SETTLE_OFFSET_M"]
    clearance = ns["MIN_VERTICAL_CLEARANCE_M"]
    place_xy = ns["corrected_place_tcp_xy"](ns["PLACE_XY"])
    place = ns["solve_dls_tcp_pose"](
        [place_xy[0], place_xy[1], z], ns["PLACE_GRIPPER_BASE_ROT"],
        ns["RIGHT_READY"], "expanded_search_place")
    place_above = ns["solve_dls_tcp_pose"](
        [place_xy[0], place_xy[1], z + clearance], ns["PLACE_GRIPPER_BASE_ROT"],
        place["pose"], "expanded_search_place_above")
    xs = [round(0.20 + 0.01*i, 3) for i in range(31)]
    ys = [round(-0.08 + 0.01*i, 3) for i in range(24)]
    previous = json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() else {}
    results = list(previous.get("results") or []) if not previous.get("complete") else []
    tested = {tuple(item["xy_m"]) for item in results}
    # Start at the target corridor, then expand radially. This produces useful
    # checkpoints early while still covering the complete rectangular domain.
    grid = sorted(((x, y) for y in ys for x in xs),
                  key=lambda q: (abs(q[1] + 0.06), abs(q[0] - 0.365)))
    for index, (x, y) in enumerate(grid, 1):
        if (x, y) in tested:
            continue
        results.append(await solve_point(x, y, place_above, place))
        OUT.write_text(json.dumps({
            "complete": False, "grid_step_m": 0.01, "tested": len(results),
            "candidate_count": len(grid), "orientation_count": len(ROTATIONS),
            "results": results,
        }, indent=2), encoding="utf-8")
        if index % 2 == 0:
            await app.next_update_async()
    feasible = [item for item in results if item["feasible"]]
    OUT.write_text(json.dumps({
        "complete": True, "grid_step_m": 0.01,
        "search_x_m": [xs[0], xs[-1]], "search_y_m": [ys[0], ys[-1]],
        "candidate_count": len(grid), "orientation_count": len(ROTATIONS),
        "feasible_count": len(feasible), "feasible": feasible, "results": results,
        "interpretation": "placement-seeded broad-orientation complete-task screen at and beyond target",
    }, indent=2), encoding="utf-8")


builtins._yumi_beyond_target_expanded_search = asyncio.ensure_future(search())
