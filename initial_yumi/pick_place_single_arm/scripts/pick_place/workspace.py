"""Load and sample the measured, qualified pickup regions."""

import random
import math
from functools import lru_cache
from pathlib import Path

from pydantic import BaseModel, ConfigDict, Field, model_validator
from manipulation.capabilities import CapabilitySelector, WorkspaceCapability

from project_paths import resolve_project_path

from .configuration import PROJECT_ROOT, load_pick_place_config


class QualifiedWorkspaceDataset(BaseModel):
    """Validated measured pickup-workspace dataset."""
    model_config = ConfigDict(extra="ignore", frozen=True, allow_inf_nan=False)

    complete: bool
    grid_step_m: float = Field(gt=0.0)
    uniform_sampling_step_m: float = Field(gt=0.0)
    qualified_cells: tuple[tuple[int, int], ...] = Field(min_length=1)
    failed_cells: tuple[tuple[int, int], ...]
    frontier_remaining_count: int = Field(ge=0)

    @model_validator(mode="after")
    def validate_campaign(self):
        """Validate that a workspace dataset is complete and internally consistent.

        Returns:
            The validated dataset instance for Pydantic's after-validator chain.

        Raises:
            ValueError: If exploration is incomplete, success and failure cells
                overlap, or qualified cells do not share one sampling lattice.
        """
        if not self.complete or self.frontier_remaining_count != 0:
            raise ValueError("workspace exploration must be complete")
        overlap = set(self.qualified_cells).intersection(self.failed_cells)
        if overlap:
            raise ValueError("qualified and failed workspace cells must be disjoint")
        stride = round(self.uniform_sampling_step_m / self.grid_step_m)
        if stride < 1 or abs(stride * self.grid_step_m - self.uniform_sampling_step_m) > 1e-9:
            raise ValueError("uniform sampling step must be an integer multiple of grid step")
        for axis in (0, 1):
            if len({cell[axis] % stride for cell in self.qualified_cells}) != 1:
                raise ValueError("qualified cells must remain on the uniform sampling lattice")
        return self


def _dataset_path(arm: str) -> Path:
    """Resolve the configured qualified-workspace dataset for an arm.

    Args:
        arm: Logical arm name present in the application configuration.

    Returns:
        Existing absolute path to the arm's JSON workspace dataset.

    Raises:
        FileNotFoundError: If the configured project-relative dataset is absent.
    """
    config = load_pick_place_config()
    arm_config = getattr(config.arms, arm)
    return resolve_project_path(
        arm_config.qualified_workspace_dataset,
        project_root=PROJECT_ROOT,
        description=f"{arm} qualified workspace dataset",
        must_exist=True,
    )


@lru_cache(maxsize=2)
def load_qualified_workspace(arm: str) -> QualifiedWorkspaceDataset:
    """Load, validate, and cache one arm's measured pickup workspace.

    Args:
        arm: Logical arm name, either ``"left"`` or ``"right"``.

    Returns:
        Immutable validated workspace dataset.

    Raises:
        ValueError: If the arm name or dataset content is invalid.
        FileNotFoundError: If the configured dataset is missing.
    """
    arm = str(arm).lower()
    if arm not in ("left", "right"):
        raise ValueError("arm must be 'left' or 'right'")
    path = _dataset_path(arm)
    dataset = QualifiedWorkspaceDataset.model_validate_json(path.read_text(encoding="utf-8"))
    return dataset


def qualified_spawn_points_xy_m(arm: str) -> tuple[tuple[float, float], ...]:
    """Return all measured qualified XY points for an arm."""
    dataset = load_qualified_workspace(arm)
    step = dataset.grid_step_m
    return tuple((cell_x * step, cell_y * step) for cell_x, cell_y in dataset.qualified_cells)


def interior_qualified_spawn_points_xy_m(arm: str) -> tuple[tuple[float, float], ...]:
    """Return qualified lattice points separated from the measured boundary.

    Random control runs use this eroded region; the complete qualified set
    remains available for dispatching a cube that is already in the scene.
    """
    dataset = load_qualified_workspace(arm)
    clearance = load_pick_place_config().shared.dispatcher_boundary_clearance_m
    layers = math.ceil(clearance / dataset.uniform_sampling_step_m - 1e-12)
    cells = set(dataset.qualified_cells)
    stride = round(dataset.uniform_sampling_step_m / dataset.grid_step_m)
    neighbor_offsets = tuple(
        (dx * stride, dy * stride)
        for dx in (-1, 0, 1)
        for dy in (-1, 0, 1)
        if dx or dy
    )
    for _ in range(layers):
        cells = {
            cell for cell in cells
            if all((cell[0] + dx, cell[1] + dy) in cells for dx, dy in neighbor_offsets)
        }
    if not cells:
        raise ValueError(f"{arm} workspace has no points after {clearance:g} m boundary clearance")
    step = dataset.grid_step_m
    return tuple(sorted((cell_x * step, cell_y * step) for cell_x, cell_y in cells))


def qualified_workspace_bounds_m(arm: str) -> tuple[tuple[float, float], tuple[float, float]]:
    """Return X and Y bounds of an arm's qualified region."""
    points = qualified_spawn_points_xy_m(arm)
    xs, ys = zip(*points)
    return (min(xs), max(xs)), (min(ys), max(ys))


def is_qualified_spawn_xy_m(arm: str, xy_m, tolerance_m: float = 1e-6) -> bool:
    """Test whether a position coincides with a measured successful cell.

    Args:
        arm: Arm whose qualified workspace is queried.
        xy_m: Candidate planar position in metres.
        tolerance_m: Maximum coordinate deviation from the dataset lattice.

    Returns:
        ``True`` only when the reconstructed lattice cell is qualified and the
        supplied coordinates agree with it within tolerance.
    """
    dataset = load_qualified_workspace(arm)
    x, y = float(xy_m[0]), float(xy_m[1])
    cell = (round(x / dataset.grid_step_m), round(y / dataset.grid_step_m))
    reconstructed = (cell[0] * dataset.grid_step_m, cell[1] * dataset.grid_step_m)
    return (
        cell in set(dataset.qualified_cells)
        and abs(x - reconstructed[0]) <= tolerance_m
        and abs(y - reconstructed[1]) <= tolerance_m
    )


class YumiWorkspaceCapabilityProvider:
    """Expose configured YuMi arms through generic workspace capabilities."""

    def capabilities(self) -> tuple[WorkspaceCapability, ...]:
        """Build capabilities for every arm declared by configuration.

        Returns:
            One capability per configured arm, including measured points and
            the arm-side anchor used to resolve overlapping workspaces.
        """
        arms = load_pick_place_config().arms
        return tuple(
            WorkspaceCapability(
                executor_id=arm_name,
                qualified_points_xy_m=qualified_spawn_points_xy_m(arm_name),
                anchor_xy_m=tuple(getattr(arms, arm_name).initial_cube_xy_m),
            )
            for arm_name in arms.__class__.model_fields
        )


def select_arm_for_cube_xy_m(xy_m) -> tuple[str, dict]:
    """Select an arm from measured workspace eligibility and anchor proximity.

    Args:
        xy_m: Observed or requested cube XY position in metres.

    Returns:
        Selected arm name and diagnostic details describing eligibility,
        workspace distance, anchor distance, and the selection policy.

    Raises:
        ValueError: If the cube lies outside both qualified pickup regions.
    """
    config = load_pick_place_config()
    xy = (float(xy_m[0]), float(xy_m[1]))
    selector = CapabilitySelector(
        YumiWorkspaceCapabilityProvider(),
        config.shared.dispatcher_workspace_tolerance_m,
    )
    selected, details = selector.select(xy)
    details["eligible_arms"] = list(details["eligible_executors"])
    return selected, details


def choose_separated_dual_arm_spawn_xy_m(previous_xy_m=None) -> tuple[float, float]:
    """Randomly choose an interior qualified point separated from the prior run.

    Args:
        previous_xy_m: Optional preceding cube position in metres.

    Returns:
        Candidate XY point from the union of both eroded qualified workspaces.
        When no candidate meets the configured separation, the farthest point
        from the previous sample is returned.
    """
    capabilities = YumiWorkspaceCapabilityProvider().capabilities()
    candidates = tuple(set(
        point
        for capability in capabilities
        for point in interior_qualified_spawn_points_xy_m(capability.executor_id)
    ))
    chooser = random.SystemRandom()
    if previous_xy_m is None:
        return chooser.choice(candidates)
    previous = (float(previous_xy_m[0]), float(previous_xy_m[1]))
    minimum = load_pick_place_config().shared.dispatcher_minimum_sample_separation_m
    separated = [point for point in candidates if math.dist(point, previous) >= minimum]
    if separated:
        return chooser.choice(separated)
    return max(candidates, key=lambda point: math.dist(point, previous))
