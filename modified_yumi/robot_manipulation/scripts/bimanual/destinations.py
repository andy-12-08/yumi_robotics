"""Named destination-bin selection for repeatable multi-bin experiments."""

import json
from pathlib import Path
from typing import Literal

from pydantic import BaseModel, ConfigDict
from pxr import Usd

from .configuration import BimanualTaskConfig


DestinationName = Literal["left", "center", "right"]


class RunRequest(BaseModel):
    """Runtime selection for one manipulation run."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    destination: DestinationName = "right"


class DestinationCatalog:
    """Resolve stable logical bin names against generated USD prim suffixes."""

    _TARGETS = {
        "left": ("tn__Binv52", (0.4504436, 0.1463090, 0.4740)),
        "center": ("tn__Binv51", (0.4504436, -0.0888557, 0.4740)),
        "right": ("tn__Binv53", (0.3632039537, -0.2500000, 0.4740)),
    }

    @classmethod
    def apply(
        cls,
        stage: Usd.Stage,
        config: BimanualTaskConfig,
        destination: DestinationName,
    ) -> BimanualTaskConfig:
        """Return a configuration targeting one named bin.

        Args:
            stage: Active Isaac USD stage used to resolve the exact prim path.
            config: Base validated manipulation configuration.
            destination: Logical bin name: ``left``, ``center``, or ``right``.

        Returns:
            Immutable configuration copy containing the selected bin path and
            reachable above-bin release center.

        Raises:
            RuntimeError: If the selected bin prim cannot be found.
        """
        prim_prefix, target_center = cls._TARGETS[destination]
        matches = [
            prim
            for prim in stage.Traverse()
            if prim.GetName().startswith(prim_prefix)
        ]
        if len(matches) != 1:
            raise RuntimeError(
                f"Expected one {destination} bin matching {prim_prefix!r}; "
                f"found {[str(prim.GetPath()) for prim in matches]}"
            )
        return config.model_copy(
            update={
                "destination_bin_path": str(matches[0].GetPath()),
                "destination_center_m": target_center,
                "bin_release_height_m": target_center[2],
            }
        )


def load_run_request(path: Path) -> RunRequest:
    """Load a runtime request, defaulting to the right bin when absent.

    Args:
        path: JSON request path, normally inside ``.runtime``.

    Returns:
        Validated immutable run request.
    """
    if not path.exists():
        return RunRequest()
    return RunRequest.model_validate_json(path.read_text(encoding="utf-8"))


def write_run_request(path: Path, request: RunRequest) -> None:
    """Persist one validated runtime request for the Isaac bridge.

    Args:
        path: Destination JSON path.
        request: Validated request to serialize.

    Returns:
        None.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(request.model_dump(), indent=2),
        encoding="utf-8",
    )
