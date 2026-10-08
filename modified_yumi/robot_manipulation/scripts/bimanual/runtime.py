"""Runtime path discovery and live-stage validation."""

from pathlib import Path

import omni.usd
from pxr import Sdf


def repository_root(source: Path) -> Path:
    """Find the repository root containing both YuMi project trees.

    Args:
        source: File or directory located inside the repository.

    Returns:
        Repository root containing ``initial_yumi`` and ``modified_yumi``.

    Raises:
        RuntimeError: If no matching ancestor exists.
    """
    for candidate in (source.resolve(), *source.resolve().parents):
        if (candidate / "initial_yumi").is_dir() and (candidate / "modified_yumi").is_dir():
            return candidate
    raise RuntimeError("Cannot locate the YuMi repository root")


def active_stage():
    """Return the active Isaac stage after validating required prims.

    Returns:
        Active USD stage containing the YuMi articulation.

    Raises:
        RuntimeError: If no stage is open or ``/yumi`` is absent.
    """
    stage = omni.usd.get_context().get_stage()
    if stage is None or not stage.GetPrimAtPath(Sdf.Path("/yumi")):
        raise RuntimeError("Open the tuned YuMi workcell stage before running the task")
    return stage
