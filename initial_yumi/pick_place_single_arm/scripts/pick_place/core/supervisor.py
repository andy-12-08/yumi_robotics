"""Explicit task supervision and fault lifecycle."""

import time
from enum import Enum
from typing import List

from pydantic import BaseModel, Field


class SupervisorMode(str, Enum):
    """Enumerate valid production-cycle lifecycle states."""
    INITIALIZING = "initializing"
    READY = "ready"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAULTED = "faulted"
    STOPPED = "stopped"


class SupervisorPolicy(BaseModel):
    """Define execution-frame and retry-attempt limits."""
    maximum_execution_frames: int = Field(gt=0)
    maximum_attempts: int = Field(gt=0)

    class Config:
        """Represent Config."""
        extra = "forbid"


class FaultRecord(BaseModel):
    """Record a timestamped production fault and its execution location."""
    code: str
    message: str
    frame: int
    attempt: int
    timestamp_s: float

    class Config:
        """Represent Config."""
        extra = "forbid"


class SupervisorSnapshot(BaseModel):
    """Capture immutable task lifecycle state for reporting."""
    mode: SupervisorMode
    frame: int
    attempt: int
    faults: List[FaultRecord]

    class Config:
        """Represent Config."""
        extra = "forbid"


class TaskSupervisor:
    """Enforce legal task-state transitions and bounded execution."""
    def __init__(self, policy: SupervisorPolicy):
        """Create a supervisor in the initializing state.

        Args:
            policy: Maximum execution-frame and attempt limits.
        """
        self.policy = policy
        self.mode = SupervisorMode.INITIALIZING
        self.faults = []

    def reset(self):
        """Clear recorded faults and restore the initializing lifecycle state."""
        self.mode = SupervisorMode.INITIALIZING
        self.faults = []

    def ready(self):
        """Transition an initialized task to ready.

        Raises:
            RuntimeError: If the supervisor is not initializing.
        """
        if self.mode != SupervisorMode.INITIALIZING:
            raise RuntimeError(f"Cannot become ready from {self.mode}")
        self.mode = SupervisorMode.READY

    def start(self):
        """Transition a ready task to running.

        Raises:
            RuntimeError: If the supervisor is not ready.
        """
        if self.mode != SupervisorMode.READY:
            raise RuntimeError(f"Cannot start from {self.mode}")
        self.mode = SupervisorMode.RUNNING

    def check_runtime(self, frame: int, attempt: int):
        """Check execution counters against configured runtime limits.

        Args:
            frame: Current global execution-frame index.
            attempt: Current one-based task-attempt number.

        Returns:
            ``True`` while limits are satisfied; otherwise records a fault and
            returns ``False``.
        """
        if frame > self.policy.maximum_execution_frames:
            return self.fault("execution_timeout", "Maximum execution frames exceeded", frame, attempt)
        if attempt > self.policy.maximum_attempts:
            return self.fault("attempt_limit", "Maximum attempts exceeded", frame, attempt)
        return True

    def fault(self, code: str, message: str, frame: int, attempt: int):
        """Record a timestamped fault and enter the faulted state.

        Args:
            code: Stable machine-readable fault code.
            message: Human-readable explanation of the failure.
            frame: Execution frame at which the failure occurred.
            attempt: Attempt number at which the failure occurred.

        Returns:
            Always ``False`` for convenient use in guard expressions.
        """
        self.faults.append(
            FaultRecord(code=code, message=message, frame=frame, attempt=attempt, timestamp_s=time.time())
        )
        self.mode = SupervisorMode.FAULTED
        return False

    def succeed(self):
        """Transition a running task to succeeded without altering fault history."""
        if self.mode == SupervisorMode.RUNNING:
            self.mode = SupervisorMode.SUCCEEDED

    def stop(self):
        """Enter the stopped state unless success or failure is already final."""
        if self.mode not in (SupervisorMode.SUCCEEDED, SupervisorMode.FAULTED):
            self.mode = SupervisorMode.STOPPED

    def snapshot(self, frame: int, attempt: int):
        """Create an immutable report of current supervision state.

        Args:
            frame: Current global execution-frame index.
            attempt: Current task-attempt number.

        Returns:
            Lifecycle mode, counters, and a defensive copy of fault records.
        """
        return SupervisorSnapshot(mode=self.mode, frame=frame, attempt=attempt, faults=list(self.faults))
