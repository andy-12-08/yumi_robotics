"""Stop an active right-arm reference executor safely."""

import builtins
import os

runner = getattr(builtins, "_right_reference_rim_lift", None)
if os.environ.get("RIGHT_PICK_PLACE_INSPECT") == "1":
    CONNECTOR_RESULT = {
        "accepted": True,
        "active": runner is not None,
        "phase": getattr(runner, "phase", None),
        "frame": getattr(runner, "frame", None),
    }
else:
    if runner is not None:
        try:
            runner.sub.unsubscribe()
        except Exception:
            pass
    builtins._right_reference_rim_lift = None
    CONNECTOR_RESULT = {"accepted": True, "stopped": runner is not None}
