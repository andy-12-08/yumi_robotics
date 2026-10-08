"""Capture the active Isaac Sim viewport for visual validation."""

from pathlib import Path
import inspect
import asyncio
import builtins

import omni.kit.viewport.utility as viewport_utility


project = Path(__file__).resolve().parents[1]
output = project / ".runtime" / "active_viewport.png"
output.parent.mkdir(parents=True, exist_ok=True)

viewport = viewport_utility.get_active_viewport()
if viewport is None:
    CONNECTOR_RESULT = {"accepted": False, "reason": "active_viewport_missing"}
else:
    capture = viewport_utility.capture_viewport_to_file(viewport, str(output))

    async def _finish_capture():
        result = await capture.wait_for_result()
        builtins._codex_viewport_capture_result = result

    # Keep both the capture and task alive after this connector call returns.
    builtins._codex_viewport_capture = capture
    builtins._codex_viewport_capture_task = asyncio.ensure_future(_finish_capture())
    CONNECTOR_RESULT = {
        "accepted": True,
        "camera": str(viewport.get_active_camera()),
        "output": str(output),
        "capture_type": str(type(capture)),
        "capture_api": str(inspect.signature(viewport_utility.capture_viewport_to_file)),
        "capture_repr": repr(capture),
        "capture_members": [name for name in dir(capture) if not name.startswith("_")],
    }
