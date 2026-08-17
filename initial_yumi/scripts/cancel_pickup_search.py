import builtins
task = getattr(builtins, "_yumi_pickup_extremes_task", None)
if task is not None and not task.done():
    task.cancel()
