"""Inspect the active right-arm executor without changing it."""
import builtins

runner = getattr(builtins, "_right_reference_rim_lift", None)
CONNECTOR_RESULT = {
    "accepted": True,
    "active": runner is not None,
    "phase": getattr(runner, "phase", None),
    "frame": getattr(runner, "frame", None),
}
