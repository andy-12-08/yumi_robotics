"""Technology-neutral interpolation helpers."""

from collections.abc import Sequence


def interpolate_values(
    start: Sequence[float],
    goal: Sequence[float],
    alpha: float,
) -> tuple[float, ...]:
    """Interpolate corresponding values at normalized progress ``alpha``.

    Args:
        start: Values at zero progress.
        goal: Values at full progress.
        alpha: Normalized interpolation progress.

    Returns:
        Interpolated values as an immutable tuple.
    """
    return tuple(
        float(first) + (float(second) - float(first)) * alpha
        for first, second in zip(start, goal)
    )
