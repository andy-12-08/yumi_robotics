"""Normalize Isaac render metadata for camera-frame freshness checks."""

from fractions import Fraction
from typing import Any


def rendering_sequence(frame: Any) -> Fraction | None:
    """Return a comparable render sequence from Isaac frame metadata.

    Args:
        frame: Mapping returned by ``Camera.get_current_frame()``.

    Returns:
        Exact render sequence, or ``None`` when metadata is unavailable.
    """
    if not isinstance(frame, dict):
        return None
    value = frame.get("rendering_frame")
    if isinstance(value, dict):
        numerator = value.get("referenceTimeNumerator")
        denominator = value.get("referenceTimeDenominator")
        try:
            return Fraction(int(numerator), int(denominator))
        except (TypeError, ValueError, ZeroDivisionError):
            return None
    try:
        return Fraction(value)
    except (TypeError, ValueError, ZeroDivisionError):
        return None
