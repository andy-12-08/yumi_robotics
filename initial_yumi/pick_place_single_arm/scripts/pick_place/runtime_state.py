"""Validated process-local state for Isaac Sim's long-lived interpreter."""

import builtins
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field


class RuntimeState(BaseModel):
    """Validated process-local state for the embedded Isaac interpreter."""
    model_config = ConfigDict(
        arbitrary_types_allowed=True,
        extra="forbid",
        validate_assignment=True,
    )

    requested_backend_arm: Literal["left", "right"] | None = None
    production_task: Any = None
    production_submission: dict[str, Any] | None = None
    production_cycle_status: dict[str, Any] | None = None
    controllers: dict[str, Any] = Field(default_factory=dict)
    shared_camera: Any = None
    shared_camera_key: Any = None
    shared_camera_stage: Any = None
    shared_camera_pose: Any = None
    lula_ik_solvers: dict[str, Any] = Field(default_factory=dict)
    cumotion_resources: dict[str, Any] = Field(default_factory=dict)


_STATE_KEY = "_yumi_runtime_state"


def runtime_state() -> RuntimeState:
    """Return the persistent validated runtime-state singleton."""
    state = getattr(builtins, _STATE_KEY, None)
    if not isinstance(state, RuntimeState):
        state = RuntimeState()
        setattr(builtins, _STATE_KEY, state)
    return state
