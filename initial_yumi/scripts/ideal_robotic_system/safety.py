"""Robot-command safety checks independent of any simulator or driver.

This is an application-level safety guard. It improves fault containment and
testability, but it is not a safety-rated controller, PLC, or emergency stop.
"""

import math
from typing import Optional, Sequence, Tuple

from pydantic import BaseModel


class SafetyPolicy(BaseModel):
    joint_limits_deg: Tuple[Tuple[float, float], ...]
    gripper_limits_m: Tuple[float, float]
    max_joint_step_deg: float
    max_gripper_step_m: float

    class Config:
        extra = "forbid"


class SafetyDecision(BaseModel):
    allowed: bool
    reason: Optional[str] = None
    joint_index: Optional[int] = None
    value: Optional[float] = None

    class Config:
        extra = "forbid"


class CommandSafetyGuard:
    """Stateful gate for joint and gripper position set-points."""

    def __init__(self, policy: SafetyPolicy):
        self.policy = policy
        self._last_joints = None
        self._last_gripper = None

    def reset(self, joints_deg: Sequence[float] = None, gripper_m: float = None):
        self._last_joints = tuple(float(v) for v in joints_deg) if joints_deg is not None else None
        self._last_gripper = float(gripper_m) if gripper_m is not None else None

    def check(self, joints_deg: Sequence[float], gripper_m: float) -> SafetyDecision:
        if len(joints_deg) != len(self.policy.joint_limits_deg):
            return SafetyDecision(allowed=False, reason="joint_count_mismatch", value=float(len(joints_deg)))

        joints = tuple(float(v) for v in joints_deg)
        gripper = float(gripper_m)
        for index, (value, limits) in enumerate(zip(joints, self.policy.joint_limits_deg)):
            if not math.isfinite(value):
                return SafetyDecision(allowed=False, reason="non_finite_joint_command", joint_index=index, value=value)
            if value < limits[0] or value > limits[1]:
                return SafetyDecision(allowed=False, reason="joint_limit_violation", joint_index=index, value=value)
            if self._last_joints is not None:
                step = abs(value - self._last_joints[index])
                if step > self.policy.max_joint_step_deg:
                    return SafetyDecision(allowed=False, reason="joint_step_limit_violation", joint_index=index, value=step)

        if not math.isfinite(gripper):
            return SafetyDecision(allowed=False, reason="non_finite_gripper_command", value=gripper)
        if not self.policy.gripper_limits_m[0] <= gripper <= self.policy.gripper_limits_m[1]:
            return SafetyDecision(allowed=False, reason="gripper_limit_violation", value=gripper)
        if self._last_gripper is not None:
            step = abs(gripper - self._last_gripper)
            if step > self.policy.max_gripper_step_m:
                return SafetyDecision(allowed=False, reason="gripper_step_limit_violation", value=step)
        return SafetyDecision(allowed=True)

    def accept(self, joints_deg: Sequence[float], gripper_m: float):
        decision = self.check(joints_deg, gripper_m)
        if decision.allowed:
            self._last_joints = tuple(float(v) for v in joints_deg)
            self._last_gripper = float(gripper_m)
        return decision


class CellSafetyState(BaseModel):
    emergency_stop_released: bool = True
    guard_closed: bool = True
    protective_stop_clear: bool = True
    controller_motors_on: bool = True
    automatic_mode: bool = True


class CellSafetyInterlock:
    """Simulation/application gate; never a substitute for safety-rated hardware."""

    def check(self, state: CellSafetyState) -> SafetyDecision:
        checks = (
            (state.emergency_stop_released, "emergency_stop_active"),
            (state.guard_closed, "guard_open"),
            (state.protective_stop_clear, "protective_stop_active"),
            (state.controller_motors_on, "controller_motors_off"),
            (state.automatic_mode, "controller_not_in_automatic_mode"),
        )
        for allowed, reason in checks:
            if not allowed:
                return SafetyDecision(allowed=False, reason=reason)
        return SafetyDecision(allowed=True)
