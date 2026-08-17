"""Optional host-authored overrides for controlled simulator experiments."""

import json
from pathlib import Path
from typing import Optional, Tuple

from pydantic import BaseModel, Field


class ExperimentConfig(BaseModel):
    forced_initial_cube_xy: Optional[Tuple[float, float]] = None
    cube_mass_kg: float = Field(default=0.040, ge=0.010, le=0.100)
    cube_color_rgb: Tuple[float, float, float] = (0.0, 0.22, 1.0)
    static_friction: float = Field(default=1.2, ge=0.1, le=2.0)
    dynamic_friction: float = Field(default=1.0, ge=0.1, le=2.0)


def load_experiment_config(path: Path) -> ExperimentConfig:
    if not path.exists():
        return ExperimentConfig()
    return ExperimentConfig.model_validate(json.loads(path.read_text(encoding="utf-8")))
