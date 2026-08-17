import builtins
import json
from pathlib import Path

root = Path(__file__).resolve().parents[1]
camera = builtins._yumi_final_autonomous_pick_place.camera
names = [name for name in dir(camera) if any(word in name.lower() for word in ("focal", "aperture", "projection"))]
values = {}
for name in names:
    if name.startswith("get_"):
        try:
            values[name] = getattr(camera, name)()
        except Exception as exc:
            values[name] = repr(exc)
(root / "camera_optics_api.json").write_text(json.dumps({"methods": names, "values": values}, indent=2, default=str), encoding="utf-8")
