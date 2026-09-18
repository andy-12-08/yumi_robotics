"""Defensive lifecycle cleanup shared by connector and robot controllers."""

from typing import Any


def release_controller(controller: Any) -> bool:
    """Stop a controller and detach every known Isaac event subscription.

    Cleanup deliberately tolerates stale objects created by an earlier module
    version. Missing, read-only, or already-destroyed attributes cannot prevent
    the remaining resources from being released.

    Args:
        controller: Current or stale controller instance, or ``None``.

    Returns:
        ``True`` when a controller object was supplied; otherwise ``False``.
    """
    if controller is None:
        return False
    try:
        controller.done = True
    except Exception:
        pass
    for attribute in ("subscription", "timeline_subscription"):
        subscription = getattr(controller, attribute, None)
        if subscription is not None:
            try:
                subscription.unsubscribe()
            except Exception:
                pass
        try:
            setattr(controller, attribute, None)
        except Exception:
            pass
    return True
