"""Validated, serializable planning data models."""

from dataclasses import asdict, dataclass
from typing import Literal


@dataclass(frozen=True)
class Phase:
    name: str
    start: str
    goal: str
    mode: Literal["empty", "loaded", "contact"]
    planner: Literal["cumotion", "constrained"]


@dataclass
class SegmentResult:
    name: str
    mode: str
    planner: str
    samples_deg: list[list[float]]
    waypoint_count: int
    duration_s: float
    joint_length_rad: float
    attempt: int = 0

    def to_dict(self) -> dict:
        return asdict(self)
