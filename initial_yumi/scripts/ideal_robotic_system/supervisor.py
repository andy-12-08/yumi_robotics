"""Explicit task supervision and fault lifecycle."""

import time
from enum import Enum
from typing import List, Optional

from pydantic import BaseModel, Field


class SupervisorMode(str, Enum):
    INITIALIZING = "initializing"
    READY = "ready"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAULTED = "faulted"
    STOPPED = "stopped"


class SupervisorPolicy(BaseModel):
    maximum_execution_frames: int = Field(gt=0)
    maximum_attempts: int = Field(gt=0)

    class Config:
        extra = "forbid"


class FaultRecord(BaseModel):
    code: str
    message: str
    frame: int
    attempt: int
    timestamp_s: float

    class Config:
        extra = "forbid"


class SupervisorSnapshot(BaseModel):
    mode: SupervisorMode
    frame: int
    attempt: int
    faults: List[FaultRecord]

    class Config:
        extra = "forbid"


class TaskSupervisor:
    def __init__(self, policy: SupervisorPolicy):
        self.policy = policy
        self.mode = SupervisorMode.INITIALIZING
        self.faults = []

    def reset(self):
        self.mode = SupervisorMode.INITIALIZING
        self.faults = []

    def ready(self):
        if self.mode != SupervisorMode.INITIALIZING:
            raise RuntimeError(f"Cannot become ready from {self.mode}")
        self.mode = SupervisorMode.READY

    def start(self):
        if self.mode != SupervisorMode.READY:
            raise RuntimeError(f"Cannot start from {self.mode}")
        self.mode = SupervisorMode.RUNNING

    def check_runtime(self, frame: int, attempt: int):
        if frame > self.policy.maximum_execution_frames:
            return self.fault("execution_timeout", "Maximum execution frames exceeded", frame, attempt)
        if attempt > self.policy.maximum_attempts:
            return self.fault("attempt_limit", "Maximum attempts exceeded", frame, attempt)
        return True

    def fault(self, code: str, message: str, frame: int, attempt: int):
        self.faults.append(
            FaultRecord(code=code, message=message, frame=frame, attempt=attempt, timestamp_s=time.time())
        )
        self.mode = SupervisorMode.FAULTED
        return False

    def succeed(self):
        if self.mode == SupervisorMode.RUNNING:
            self.mode = SupervisorMode.SUCCEEDED

    def stop(self):
        if self.mode not in (SupervisorMode.SUCCEEDED, SupervisorMode.FAULTED):
            self.mode = SupervisorMode.STOPPED

    def snapshot(self, frame: int, attempt: int):
        return SupervisorSnapshot(mode=self.mode, frame=frame, attempt=attempt, faults=list(self.faults))
