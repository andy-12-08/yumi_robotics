"""Simulator-independent state decisions for a pick-place control loop."""

from typing import Literal

from pydantic import Field

from manipulation.models import ContractModel


PickPlaceStep = Literal[
    "inactive",
    "initialize",
    "start_perception",
    "runtime_fault",
    "recover",
    "execute",
]


class PickPlaceProgress(ContractModel):
    """Capture the minimal runtime state needed to classify one task tick."""

    running: bool
    done: bool
    was_running: bool
    ready_for_run: bool
    started: bool
    runtime_allowed: bool
    recovery_active: bool
    frame: int = Field(ge=0)
    attempt: int = Field(ge=0)


class PickPlaceTransition(ContractModel):
    """Describe the next orchestration step and its diagnostic reason."""

    step: PickPlaceStep
    reason: str


class PickPlaceTaskOrchestrator:
    """Classify task progress without importing a robot or simulator runtime."""

    def next_transition(self, progress: PickPlaceProgress) -> PickPlaceTransition:
        """Select the next operation for one control-loop tick.

        Args:
            progress: Current timeline, startup, supervision, and recovery state.

        Returns:
            Immutable transition naming the next backend operation.
        """
        if not progress.running or progress.done:
            return PickPlaceTransition(step="inactive", reason="not_running_or_done")
        if not progress.was_running:
            return PickPlaceTransition(step="initialize", reason="first_running_tick")
        if not progress.started:
            return PickPlaceTransition(
                step="start_perception", reason="task_not_started"
            )
        if not progress.runtime_allowed:
            return PickPlaceTransition(
                step="runtime_fault", reason="supervisor_rejected_runtime"
            )
        if progress.recovery_active:
            return PickPlaceTransition(step="recover", reason="recovery_active")
        return PickPlaceTransition(step="execute", reason="normal_execution")
