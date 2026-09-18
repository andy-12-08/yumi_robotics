"""Sample the dual-arm workspace and dispatch the appropriate arm."""

from pydantic import BaseModel, ConfigDict

from .launch import launch
from .configuration import PROJECT_ROOT, load_production_config
from .workspace import choose_separated_dual_arm_spawn_xy_m, select_arm_for_cube_xy_m


HISTORY_PATH = PROJECT_ROOT / ".runtime" / "dispatcher_history.json"


class DispatcherHistory(BaseModel):
    """Persist the previous automatic-dispatch sample."""
    model_config = ConfigDict(extra="forbid")
    previous_sample_xy_m: tuple[float, float] | None = None


def _load_history():
    """Load the preceding accepted sample used for separation control.

    Returns:
        Validated dispatcher history, or an empty history when the file is
        missing, unreadable, or invalid.
    """
    if not HISTORY_PATH.exists():
        return DispatcherHistory()
    try:
        return DispatcherHistory.model_validate_json(HISTORY_PATH.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return DispatcherHistory()


def _save_sample(xy_m):
    """Persist the most recently accepted cube XY."""
    HISTORY_PATH.parent.mkdir(parents=True, exist_ok=True)
    history = DispatcherHistory(previous_sample_xy_m=xy_m)
    HISTORY_PATH.write_text(history.model_dump_json(indent=2), encoding="utf-8")


def launch_random_qualified_cube():
    """Sample an interior qualified point and dispatch its eligible arm.

    Returns:
        Production submission metadata including arm-selection diagnostics.

    Side Effects:
        Schedules an asynchronous production cycle and, when accepted, persists
        the sampled cube position for separation from the next run.
    """
    previous = _load_history().previous_sample_xy_m
    cube_xy = choose_separated_dual_arm_spawn_xy_m(previous)
    arm, selection = select_arm_for_cube_xy_m(cube_xy)
    selection.update({
        "dispatcher_position_source": "separated_random_qualified_workspace_sample",
        "previous_sample_xy_m": list(previous) if previous is not None else None,
        "sample_separation_m": (
            None if previous is None else
            ((cube_xy[0] - previous[0]) ** 2 + (cube_xy[1] - previous[1]) ** 2) ** 0.5
        ),
        "minimum_sample_separation_m": (
            load_production_config().shared.dispatcher_minimum_sample_separation_m
        ),
    })
    result = launch(arm, initial_cube_xy_m=cube_xy, selection=selection)
    if result.get("accepted"):
        _save_sample(cube_xy)
    return result
