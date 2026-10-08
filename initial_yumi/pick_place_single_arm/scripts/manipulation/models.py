"""Simulator-independent data contracts for manipulation components."""

from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator


Vector3 = tuple[float, float, float]
RotationMatrix3 = tuple[Vector3, Vector3, Vector3]


class ContractModel(BaseModel):
    """Base class for immutable and strictly validated component contracts."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)


class Pose3D(ContractModel):
    """Represent a Cartesian pose in an explicitly named reference frame."""

    frame: str = Field(min_length=1)
    position_m: Vector3
    rotation: RotationMatrix3


class RigidObjectProfile(ContractModel):
    """Describe a rigid manipulation object independently of its simulator."""

    object_id: str = Field(min_length=1)
    shape: Literal["box"]
    dimensions_m: Vector3
    mass_kg: float = Field(gt=0.0)
    color_rgb: Vector3
    static_friction: float = Field(ge=0.0)
    dynamic_friction: float = Field(ge=0.0)
    contact_offset_m: float = Field(ge=0.0)
    perception_label: str = Field(min_length=1)

    @model_validator(mode="after")
    def validate_physical_properties(self) -> "RigidObjectProfile":
        """Validate dimensions, color channels, and friction ordering.

        Returns:
            The validated rigid-object profile.

        Raises:
            ValueError: If physical dimensions, color, or friction are invalid.
        """
        if any(value <= 0.0 for value in self.dimensions_m):
            raise ValueError("object dimensions must be positive")
        if any(not 0.0 <= value <= 1.0 for value in self.color_rgb):
            raise ValueError("object color channels must lie in [0, 1]")
        if self.dynamic_friction > self.static_friction:
            raise ValueError("dynamic friction cannot exceed static friction")
        return self


class PlacementTargetProfile(ContractModel):
    """Describe a task destination and its acceptance visualization."""

    target_id: str = Field(min_length=1)
    pose: Pose3D
    position_tolerance_m: float = Field(gt=0.0)
    marker_half_size_m: float = Field(gt=0.0)
    marker_color_rgb: Vector3

    @model_validator(mode="after")
    def validate_marker_color(self) -> "PlacementTargetProfile":
        """Require normalized RGB channels for target visualization.

        Returns:
            The validated placement-target profile.

        Raises:
            ValueError: If any marker color channel lies outside ``[0, 1]``.
        """
        if any(not 0.0 <= value <= 1.0 for value in self.marker_color_rgb):
            raise ValueError("target marker color channels must lie in [0, 1]")
        return self


class RobotState(ContractModel):
    """Describe the measured joint and end-effector state of one robot arm."""

    robot_id: str = Field(min_length=1)
    arm_id: str = Field(min_length=1)
    joint_names: tuple[str, ...]
    joint_positions_rad: tuple[float, ...]
    end_effector_pose: Pose3D | None = None
    timestamp_s: float = Field(ge=0.0)

    @model_validator(mode="after")
    def require_matching_joint_dimensions(self) -> "RobotState":
        """Ensure every named joint has exactly one measured position.

        Returns:
            The validated robot state.

        Raises:
            ValueError: If joint names and positions have different lengths.
        """
        if len(self.joint_names) != len(self.joint_positions_rad):
            raise ValueError("joint names and positions must have equal length")
        return self


class EndEffector(ContractModel):
    """Identify an independently commandable robot end effector."""

    end_effector_id: str = Field(min_length=1)
    arm_id: str = Field(min_length=1)
    tool_frame: str = Field(min_length=1)
    kind: str = Field(min_length=1)


class IkRequest(ContractModel):
    """Request a joint solution for a target tool pose."""

    arm_id: str = Field(min_length=1)
    target_pose: Pose3D
    seed_positions_rad: tuple[float, ...]
    position_tolerance_m: float = Field(gt=0.0)
    orientation_tolerance_rad: float = Field(gt=0.0)


class IkResult(ContractModel):
    """Report whether IK succeeded and return its solution or failure reason."""

    succeeded: bool
    joint_positions_rad: tuple[float, ...] | None = None
    position_error_m: float | None = Field(default=None, ge=0.0)
    orientation_error_rad: float | None = Field(default=None, ge=0.0)
    reason: str | None = None

    @model_validator(mode="after")
    def require_solution_for_success(self) -> "IkResult":
        """Require successful IK results to contain joint positions.

        Returns:
            The validated IK result.

        Raises:
            ValueError: If a successful result has no joint solution.
        """
        if self.succeeded and self.joint_positions_rad is None:
            raise ValueError("successful IK result requires joint positions")
        return self


class MotionPlanRequest(ContractModel):
    """Request a collision-checked path between two robot states."""

    arm_id: str = Field(min_length=1)
    start_positions_rad: tuple[float, ...]
    goal_positions_rad: tuple[float, ...]
    segment_name: str = Field(min_length=1)


class MotionPlan(ContractModel):
    """Contain a time-ordered joint trajectory produced by a planner."""

    arm_id: str = Field(min_length=1)
    segment_name: str = Field(min_length=1)
    waypoints_rad: tuple[tuple[float, ...], ...]
    duration_s: float = Field(ge=0.0)
    planner: str = Field(min_length=1)


class ObservationRequest(ContractModel):
    """Describe the object and region a perception provider should observe."""

    object_id: str = Field(min_length=1)
    expected_pose: Pose3D | None = None
    maximum_age_s: float = Field(gt=0.0)
    metadata: dict[str, Any] = Field(default_factory=dict)


class ObjectObservation(ContractModel):
    """Represent one timestamped object-pose estimate and its confidence."""

    object_id: str = Field(min_length=1)
    pose: Pose3D
    timestamp_s: float = Field(ge=0.0)
    confidence: float = Field(ge=0.0, le=1.0)
    source: str = Field(min_length=1)
    metadata: dict[str, Any] = Field(default_factory=dict)


class CollisionCheckResult(ContractModel):
    """Report whether a proposed motion satisfies collision policy."""

    allowed: bool
    minimum_clearance_m: float | None = None
    reason: str | None = None
    metadata: dict[str, Any] = Field(default_factory=dict)


class TaskContext(ContractModel):
    """Provide robot and object state needed to construct a task plan."""

    task_id: str = Field(min_length=1)
    robot_state: RobotState
    observation: ObjectObservation
    target_pose: Pose3D
    metadata: dict[str, Any] = Field(default_factory=dict)


class TaskPlan(ContractModel):
    """Contain ordered motion segments and task-level planning evidence."""

    task_id: str = Field(min_length=1)
    segments: tuple[MotionPlan, ...]
    metadata: dict[str, Any] = Field(default_factory=dict)


class VerificationContext(ContractModel):
    """Provide measured terminal evidence to a task verifier."""

    task_id: str = Field(min_length=1)
    observation: ObjectObservation | None = None
    robot_state: RobotState | None = None
    metadata: dict[str, Any] = Field(default_factory=dict)


class TaskResult(ContractModel):
    """Represent a terminal task outcome independent of robot or simulator."""

    task_id: str = Field(min_length=1)
    status: Literal["completed", "failed", "cancelled"]
    succeeded: bool
    reason: str | None = None
    evidence: dict[str, Any] = Field(default_factory=dict)

    @model_validator(mode="after")
    def require_consistent_status(self) -> "TaskResult":
        """Keep the success flag consistent with the terminal status.

        Returns:
            The validated task result.

        Raises:
            ValueError: If success is true for a non-completed status.
        """
        if self.succeeded and self.status != "completed":
            raise ValueError("only a completed task may be successful")
        return self
