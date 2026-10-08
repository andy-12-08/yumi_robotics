"""Stop an active left-arm reference executor safely."""

import builtins

runner = getattr(builtins, "_real_reference_rim_lift", None)
if runner is not None:
    runner.done = True
    try:
        runner.sub.unsubscribe()
    except Exception:
        pass
    try:
        runner.csub.unsubscribe()
    except Exception:
        pass
builtins._real_reference_rim_lift = None
CONNECTOR_RESULT = {"accepted": True, "stopped": runner is not None}
