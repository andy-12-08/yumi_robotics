import builtins
import json
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]
controller = builtins._yumi_final_autonomous_pick_place
objects = []
value = controller.perception
for _ in range(6):
    objects.append({"type": f"{type(value).__module__}.{type(value).__name__}", "dict": {k: repr(v) for k, v in getattr(value, "__dict__", {}).items() if not k.startswith("_")}})
    next_value = None
    for name in ("sensor", "perception", "adapter", "estimator", "pose_estimator", "detector"):
        candidate = getattr(value, name, None)
        if candidate is not None and candidate is not value:
            next_value = candidate
            break
    if next_value is None:
        break
    value = next_value
(root / "live_perception_stack.json").write_text(json.dumps({
    "module_file": getattr(sys.modules.get("ideal_robotic_system.isaac_rgbd"), "__file__", None),
    "objects": objects,
}, indent=2), encoding="utf-8")
