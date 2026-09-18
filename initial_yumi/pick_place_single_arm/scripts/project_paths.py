"""Portable, validated paths for the pick-place application.

The application normally discovers its root from the Python source file that
is being executed.  ``YUMI_PICK_PLACE_ROOT`` is an explicit override for
embedded environments such as the Isaac Sim Script Editor, where ``__file__``
may refer to a temporary wrapper rather than this repository.
"""

from __future__ import annotations

import os
from pathlib import Path


PROJECT_ROOT_ENV = "YUMI_PICK_PLACE_ROOT"
_CONFIG_MARKER = Path("config") / "yumi_pick_place_config.json"
_SCRIPTS_MARKER = Path("scripts")


class ProjectPathError(RuntimeError):
    """Raised when the application root or a project-owned path is invalid."""


def _normalized(path: os.PathLike[str] | str) -> Path:
    """Expand user syntax and return an absolute canonical path.

    Args:
        path: Filesystem path to normalize.

    Returns:
        The expanded and resolved path.
    """
    return Path(path).expanduser().resolve()


def is_project_root(path: os.PathLike[str] | str) -> bool:
    """Determine whether a directory contains the required project markers.

    Args:
        path: Candidate project directory.

    Returns:
        ``True`` when the configuration file and scripts directory exist.
    """
    candidate = _normalized(path)
    return (candidate / _CONFIG_MARKER).is_file() and (
        candidate / _SCRIPTS_MARKER
    ).is_dir()


def validate_project_root(path: os.PathLike[str] | str, *, source: str) -> Path:
    """Validate and normalize a candidate application root.

    Args:
        path: Candidate root directory.
        source: Human-readable origin used in validation errors.

    Returns:
        The normalized project root.

    Raises:
        ProjectPathError: If required project markers are absent.
    """
    candidate = _normalized(path)
    if not is_project_root(candidate):
        raise ProjectPathError(
            f"Invalid pick-place project root from {source}: {candidate}. "
            f"Expected {_CONFIG_MARKER.as_posix()} and scripts/."
        )
    return candidate


def _ancestors(path: Path):
    """Yield a path's containing directory followed by each parent directory.

    Args:
        path: File or directory from which discovery begins.

    Yields:
        Candidate directories ordered from nearest to farthest.
    """
    start = path if path.is_dir() else path.parent
    yield start
    yield from start.parents


def discover_project_root(
    anchor_file: os.PathLike[str] | str | None = None,
    *,
    explicit_root: os.PathLike[str] | str | None = None,
    cwd: os.PathLike[str] | str | None = None,
) -> Path:
    """Discover the application root without assuming a user or drive layout.

    Args:
        anchor_file: Optional source path used as the upward-search origin.
        explicit_root: Optional caller-supplied project root.
        environment_variable: Environment variable permitted to override discovery.

    Returns:
        Resolved application root containing the required project markers.

    Raises:
        FileNotFoundError: If no valid root can be discovered.
    """
    if explicit_root is not None:
        return validate_project_root(explicit_root, source="explicit argument")

    environment_root = os.environ.get(PROJECT_ROOT_ENV)
    if environment_root:
        return validate_project_root(
            environment_root, source=f"environment variable {PROJECT_ROOT_ENV}"
        )

    search_starts = []
    if anchor_file is not None:
        search_starts.append(_normalized(anchor_file))
    search_starts.append(_normalized(cwd) if cwd is not None else Path.cwd().resolve())

    visited = set()
    for start in search_starts:
        for candidate in _ancestors(start):
            if candidate in visited:
                continue
            visited.add(candidate)
            if is_project_root(candidate):
                return candidate

    searched = ", ".join(str(path) for path in search_starts)
    raise ProjectPathError(
        "Could not locate the pick-place project root. "
        f"Searched from: {searched}. Run a repository script directly, change "
        f"to the application directory, or set {PROJECT_ROOT_ENV} to the "
        "pick_place_single_arm directory."
    )


def resolve_project_path(
    relative_path: os.PathLike[str] | str,
    *,
    project_root: os.PathLike[str] | str,
    description: str = "project path",
    must_exist: bool = False,
) -> Path:
    """Resolve a project-relative path while preventing directory escape.

    Args:
        relative_path: Portable path relative to the project root.
        project_root: Trusted project boundary.
        description: Resource name used in validation errors.
        must_exist: Whether absence should raise immediately.

    Returns:
        Resolved path contained by the project root.
    """
    relative = Path(relative_path)
    if relative.is_absolute():
        raise ProjectPathError(
            f"{description} must be project-relative, not absolute: {relative}"
        )
    root = validate_project_root(project_root, source="path resolution")
    resolved = (root / relative).resolve()
    if not resolved.is_relative_to(root):
        raise ProjectPathError(
            f"{description} escapes the project root: {relative}"
        )
    if must_exist and not resolved.exists():
        raise ProjectPathError(f"{description} does not exist: {resolved}")
    return resolved


def require_within_directory(
    path: os.PathLike[str] | str,
    *,
    directory: os.PathLike[str] | str,
    description: str = "path",
    must_exist: bool = False,
) -> Path:
    """Validate that a resolved or user-supplied path stays within a boundary.

    Args:
        path: Candidate filesystem path.
        directory: Trusted containing directory.
        description: Resource name used in validation errors.
        must_exist: Whether absence should raise immediately.

    Returns:
        Resolved candidate path after containment and existence checks.
    """
    boundary = _normalized(directory)
    resolved = _normalized(path)
    if not resolved.is_relative_to(boundary):
        raise ProjectPathError(
            f"{description} must remain inside {boundary}: {resolved}"
        )
    if must_exist and not resolved.exists():
        raise ProjectPathError(f"{description} does not exist: {resolved}")
    return resolved


def resolve_yumi_asset(
    relative_path: os.PathLike[str] | str,
    *,
    project_root: os.PathLike[str] | str,
    must_exist: bool = True,
) -> Path:
    """Resolve an asset inside the preserved sibling YuMi source tree.

    Args:
        relative_path: Asset path relative to the YuMi source directory.
        project_root: Pick/place application root.
        must_exist: Whether absence should raise immediately.

    Returns:
        Resolved, containment-validated YuMi asset path.
    """
    root = validate_project_root(project_root, source="YuMi asset resolution")
    asset_root = (root.parent / "yumi").resolve()
    relative = Path(relative_path)
    if relative.is_absolute():
        raise ProjectPathError(f"YuMi asset path must be relative: {relative}")
    resolved = (asset_root / relative).resolve()
    if not resolved.is_relative_to(asset_root):
        raise ProjectPathError(f"YuMi asset path escapes its root: {relative}")
    if must_exist and not resolved.exists():
        raise ProjectPathError(f"YuMi asset does not exist: {resolved}")
    return resolved
