"""Behavioral protocols implemented by manipulation-system adapters."""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from .models import (
    CollisionCheckResult,
    EndEffector,
    IkRequest,
    IkResult,
    MotionPlan,
    MotionPlanRequest,
    ObservationRequest,
    ObjectObservation,
    RobotState,
    TaskContext,
    TaskPlan,
    TaskResult,
    VerificationContext,
)


@runtime_checkable
class RobotAdapter(Protocol):
    """Expose robot state and commands without simulator-specific imports."""

    @property
    def robot_id(self) -> str:
        """Return the stable identifier of the adapted robot."""
        ...

    def read_state(self, arm_id: str) -> RobotState:
        """Read the current state of one logical arm.

        Args:
            arm_id: Logical arm identifier understood by the adapter.

        Returns:
            Current joint and optional end-effector state.
        """
        ...

    def end_effectors(self) -> tuple[EndEffector, ...]:
        """Return the end effectors exposed by the adapted robot."""
        ...

    def command_joint_positions(
        self,
        arm_id: str,
        positions_rad: tuple[float, ...],
    ) -> None:
        """Command one arm to the supplied joint positions.

        Args:
            arm_id: Logical arm receiving the command.
            positions_rad: Joint targets in the adapter's documented order.
        """
        ...


@runtime_checkable
class MotionPlanner(Protocol):
    """Solve pose targets and plan collision-checked joint motion."""

    def solve_pose(self, request: IkRequest) -> IkResult:
        """Solve one inverse-kinematics request and return diagnostics."""
        ...

    def plan(self, request: MotionPlanRequest) -> MotionPlan:
        """Plan a time-ordered joint path for one requested segment."""
        ...


@runtime_checkable
class PerceptionProvider(Protocol):
    """Produce current object observations for task planning and recovery."""

    def observe(self, request: ObservationRequest) -> ObjectObservation:
        """Acquire and validate one object observation."""
        ...


@runtime_checkable
class CollisionChecker(Protocol):
    """Evaluate proposed motion against an environment collision policy."""

    def validate(self, plan: MotionPlan) -> CollisionCheckResult:
        """Return collision-policy evidence for a proposed motion plan."""
        ...


@runtime_checkable
class ManipulationTask(Protocol):
    """Construct an executable plan from robot, object, and target state."""

    def create_plan(self, context: TaskContext) -> TaskPlan:
        """Build a task plan from the supplied planning context."""
        ...


@runtime_checkable
class TaskVerifier(Protocol):
    """Classify terminal physical evidence for a manipulation task."""

    def verify(self, context: VerificationContext) -> TaskResult:
        """Return the terminal task result derived from measured evidence."""
        ...
