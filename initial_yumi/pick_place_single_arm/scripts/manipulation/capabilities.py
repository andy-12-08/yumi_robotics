"""Generic capability-based executor selection for manipulation tasks."""

from __future__ import annotations

import math
from typing import Protocol

from pydantic import BaseModel, ConfigDict, Field


class WorkspaceCapability(BaseModel):
    """Describe one executor's measured planar task capability."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    executor_id: str = Field(min_length=1)
    qualified_points_xy_m: tuple[tuple[float, float], ...] = Field(min_length=1)
    anchor_xy_m: tuple[float, float]

    def distance_to_workspace(self, xy_m: tuple[float, float]) -> float:
        """Return distance from a point to the nearest qualified sample.

        Args:
            xy_m: Candidate planar position in metres.

        Returns:
            Euclidean distance to the nearest measured qualified point.
        """
        return min(math.dist(xy_m, point) for point in self.qualified_points_xy_m)


class CapabilityProvider(Protocol):
    """Supply task executors without prescribing robot count or arm names."""

    def capabilities(self) -> tuple[WorkspaceCapability, ...]:
        """Return all configured executor capabilities.

        Returns:
            Immutable capability records available to task dispatch.
        """
        ...


class CapabilitySelector:
    """Select an eligible executor using workspace and anchor proximity."""

    def __init__(self, provider: CapabilityProvider, tolerance_m: float) -> None:
        """Configure capability selection.

        Args:
            provider: Source of available executor capabilities.
            tolerance_m: Maximum distance from a qualified sample.
        """
        self.provider = provider
        self.tolerance_m = float(tolerance_m)

    def select(self, xy_m: tuple[float, float]) -> tuple[str, dict]:
        """Select the best qualified executor for a planar task position.

        Args:
            xy_m: Requested planar task position in metres.

        Returns:
            Executor identifier and selection diagnostics.

        Raises:
            ValueError: If no capability covers the requested position.
        """
        capabilities = self.provider.capabilities()
        workspace_distances = {
            item.executor_id: item.distance_to_workspace(xy_m)
            for item in capabilities
        }
        eligible = tuple(
            item for item in capabilities
            if workspace_distances[item.executor_id] <= self.tolerance_m
        )
        if not eligible:
            raise ValueError(
                f"position is outside every qualified capability: "
                f"xy={xy_m}, distances_m={workspace_distances}"
            )
        anchor_distances = {
            item.executor_id: math.dist(xy_m, item.anchor_xy_m)
            for item in eligible
        }
        selected = min(
            eligible,
            key=lambda item: (anchor_distances[item.executor_id], item.executor_id),
        )
        return selected.executor_id, {
            "eligible_executors": [item.executor_id for item in eligible],
            "workspace_distances_m": workspace_distances,
            "anchor_distances_m": anchor_distances,
            "selection_policy": (
                "qualified-capability eligibility then nearest executor anchor"
            ),
        }
