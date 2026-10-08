"""Report cuMotion obstacle/sphere coordinates in its native planning frame."""
import json
import sys
from pathlib import Path

import cumotion
import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory

PROJECT = HERE.parent
REPO = PROJECT.parents[1]
cfg = json.loads((PROJECT / "config/right_cumotion_pipeline.json").read_text())
task = load_config(PROJECT / "config/bimanual_pick_place.json")
stage = active_stage()
factory = PlanningWorldFactory(stage, task, cfg)
backend = CumotionBackend(
    RobotAssetFactory(REPO, PROJECT / ".runtime", cfg).build("empty"),
    factory,
    cfg,
)
backend.world.world_view.update()
robot_inspector = cumotion.create_robot_world_inspector(
    backend.robot.robot_description, backend.world.world_view
)
world_inspector = cumotion.create_world_inspector(backend.world.world_view)


def serial(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    try:
        return [float(x) for x in value]
    except Exception:
        return repr(value)


poses = {}
for index, handle in enumerate(backend.world._all_obstacle_handles):
    if index not in (12, 13):
        continue
    pose = world_inspector.pose(handle)
    attrs = {}
    for name in dir(pose):
        if name.startswith("_"):
            continue
        try:
            value = getattr(pose, name)
            if callable(value):
                continue
            attrs[name] = serial(value)
        except Exception as exc:
            attrs[name] = f"ERROR: {exc}"
    poses[str(index)] = {
        "path": backend.obstacles[index],
        "repr": repr(pose),
        "attributes": attrs,
    }

home = np.radians(cfg["fixed_poses_deg"]["home"])
spheres = robot_inspector.world_collision_sphere_positions(home)
radii = robot_inspector.world_collision_sphere_radii()
target_spheres = []
for index, center in enumerate(spheres):
    if index == 7:
        target_spheres.append({
            "index": index,
            "frame": robot_inspector.world_collision_sphere_frame_name(index),
            "center": serial(np.asarray(center)),
            "radius": float(radii[index]),
            "distances": {
                str(oi): float(robot_inspector.distance_to_obstacle(handle, index, home))
                for oi, handle in enumerate(backend.world._all_obstacle_handles)
                if oi in (12, 13)
            },
        })

world_to_base = factory.world_to_robot_base()
rows = factory.obstacle_boxes()
out = {
    "world_to_robot_base": [serial(x.numpy()) for x in world_to_base],
    "source_boxes_world": {
        path: {"center": serial(center), "size": serial(size)}
        for path, center, size in rows if path in ("/planner/housing/3", "/planner/housing/4")
    },
    "internal_obstacle_poses": poses,
    "home_spheres": target_spheres,
}
path = PROJECT / ".runtime/right_world_frame_diagnostic.json"
path.write_text(json.dumps(out, indent=2))
CONNECTOR_RESULT = {"accepted": True, "output": str(path), "diagnostic": out}
