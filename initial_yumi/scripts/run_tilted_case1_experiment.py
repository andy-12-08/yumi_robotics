"""Experiment-only loader for the smallest feasible case-1 tilt."""
import builtins
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
controller_path = ROOT / "scripts" / "final_autonomous_pick_place.py"
search = json.loads((ROOT / "tilted_case1_search.json").read_text(encoding="utf-8"))
rotation = search["best"]["rotation"]
source = controller_path.read_text(encoding="utf-8")

replacements = {
    "WORKSPACE_X = [0.275, 0.430]": "WORKSPACE_X = [0.250, 0.450]",
    "WORKSPACE_Y = [-0.285, -0.045]": "WORKSPACE_Y = [-0.300, -0.040]",
    "PICKUP_WORKSPACE_X = [0.285, 0.425]": "PICKUP_WORKSPACE_X = [0.250, 0.450]",
    "PICKUP_WORKSPACE_Y = [-0.280, -0.100]": "PICKUP_WORKSPACE_Y = [-0.300, -0.075]",
    "    return all(value >= -eps for value in signs) or all(value <= eps for value in signs)":
        "    return True  # experiment-only explicit candidate",
}
for old, new in replacements.items():
    if old not in source:
        raise RuntimeError(f"Experiment patch no longer matches: {old}")
    source = source.replace(old, new, 1)

anchor = "LIFT_GRIPPER_BASE_ROT = ["
position = source.index(anchor)
source = source[:position] + f"TILTED_CASE1_ROT = {rotation!r}\n" + source[position:]
source = source.replace(
    'PICK_GRIPPER_BASE_ROT, descent_seed, "pick")',
    'TILTED_CASE1_ROT, descent_seed, "pick")', 1)
source = source.replace(
    'PICK_GRIPPER_BASE_ROT, descent_seed, f"pick_descent_{descent_index}"',
    'TILTED_CASE1_ROT, descent_seed, f"pick_descent_{descent_index}"')
source = source.replace(
    'PICK_GRIPPER_BASE_ROT, descent_seed,\n                        f"pick_descent_{descent_index}_recovery"',
    'TILTED_CASE1_ROT, descent_seed,\n                        f"pick_descent_{descent_index}_recovery"')
source = source.replace(
    'lift = solve_dls_tcp_pose(lift_target, LIFT_GRIPPER_BASE_ROT, pick["pose"], "lift")',
    'lift = solve_dls_tcp_pose(lift_target, TILTED_CASE1_ROT, pick["pose"], "lift")', 1)
source = source.replace(
    'lift = solve_dls_tcp_pose(lift_target, LIFT_GRIPPER_BASE_ROT, self.pick_pose, "post_close_lift")',
    'lift = solve_dls_tcp_pose(lift_target, TILTED_CASE1_ROT, self.pick_pose, "post_close_lift")', 1)

namespace = {"__file__": str(controller_path), "__name__": "__tilted_case1_experiment__"}
exec(compile(source, str(controller_path), "exec"), namespace)
builtins._yumi_expanded_pickup_namespace = namespace
