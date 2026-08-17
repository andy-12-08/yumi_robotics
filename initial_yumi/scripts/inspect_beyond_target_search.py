import builtins
import json
from pathlib import Path

root = Path(__file__).resolve().parents[1]
task = getattr(builtins, "_yumi_beyond_target_expanded_search", None)
payload = {"exists": task is not None, "done": task.done() if task else None}
if task is not None and task.done():
    try:
        payload["result"] = task.result()
    except Exception as exc:
        payload["exception"] = repr(exc)
(root / "right_arm_beyond_target_search_status.json").write_text(json.dumps(payload, indent=2))
