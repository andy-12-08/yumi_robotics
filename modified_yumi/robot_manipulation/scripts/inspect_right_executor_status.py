import builtins

run = getattr(builtins, "_right_reference_rim_lift", None)
CONNECTOR_RESULT = {
    "exists": run is not None,
    "done": None if run is None else run.done,
    "phase": None if run is None else run.phase,
    "frame": None if run is None else run.frame,
    "tick": None if run is None else run.tick,
}
