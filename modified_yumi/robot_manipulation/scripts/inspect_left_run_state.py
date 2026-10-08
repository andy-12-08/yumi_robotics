import builtins

run = getattr(builtins, "_real_reference_rim_lift", None)
if run is None:
    CONNECTOR_RESULT = {"accepted": False, "reason": "runner_missing"}
else:
    CONNECTOR_RESULT = {
        "accepted": True,
        "phase": run.phase,
        "frame": run.frame,
        "tick": run.tick,
        "done": run.done,
        "center_m": run.center().tolist(),
        "maximum_center_m": None if run.max_center is None else run.max_center.tolist(),
    }
