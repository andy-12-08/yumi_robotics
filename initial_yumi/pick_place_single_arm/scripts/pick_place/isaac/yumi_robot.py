"""Isaac Sim robot adapter for the calibrated dual-arm YuMi asset."""

from __future__ import annotations

import math
import time
from typing import Any, Literal

from manipulation.models import EndEffector, RobotState
from pick_place.arm_profile import ArmProfile, get_arm_profile
from pick_place.core.control import JointPositionCommand
from pick_place.isaac.control import IsaacJointDriveController
from pick_place.isaac.yumi_geometry import YumiArmGeometry, build_yumi_arm_geometry


class YumiRobotDefinition:
    """Own all calibrated, arm-specific YuMi profile and geometry data."""

    def __init__(self, profile: ArmProfile, geometry: YumiArmGeometry) -> None:
        """Store one arm's immutable behavior and physical description.

        Args:
            profile: Validated motion, camera, and park calibration.
            geometry: Joint paths, tool frames, collision, and finger geometry.
        """
        self.profile = profile
        self.geometry = geometry

    @classmethod
    def for_arm(cls, arm_id: Literal["left", "right"]) -> "YumiRobotDefinition":
        """Build the complete YuMi definition for one logical arm.

        Args:
            arm_id: Validated YuMi arm identifier.

        Returns:
            Definition containing all arm-specific calibration and geometry.
        """
        return cls(get_arm_profile(arm_id), build_yumi_arm_geometry(arm_id))

    def create_adapter(self, stage: Any) -> "YumiIsaacRobotAdapter":
        """Bind this definition to an active Isaac USD stage.

        Args:
            stage: Active USD stage containing the YuMi asset.

        Returns:
            Drive and state adapter for the defined arm.
        """
        return YumiIsaacRobotAdapter(stage, self.profile, self.geometry)


class YumiIsaacRobotAdapter(IsaacJointDriveController):
    """Expose the validated YuMi drives through the reusable robot contract.

    The class inherits the existing command implementation so controller timing,
    gains, units, and USD writes remain behaviorally identical. Generic clients
    may additionally read SI-unit state and issue radian joint targets.
    """

    def __init__(
        self,
        stage: Any,
        profile: ArmProfile,
        geometry: YumiArmGeometry,
    ) -> None:
        """Bind one selected YuMi arm to the active Isaac stage.

        Args:
            stage: Active USD stage containing the calibrated YuMi asset.
            profile: Immutable arm calibration and logical identity.
            geometry: Generated YuMi joint, tool, and collision paths.
        """
        super().__init__(
            stage,
            geometry.active_joint_paths,
            geometry.gripper_joint_paths,
        )
        self.profile = profile
        self.geometry = geometry

    @property
    def robot_id(self) -> str:
        """Return the stable identifier of the adapted robot asset."""
        return "abb_yumi"

    @property
    def arm_id(self) -> str:
        """Return the logical arm bound to this adapter."""
        return self.profile.name

    @property
    def park_pose_deg(self) -> tuple[float, ...]:
        """Return the arm's calibrated fixed park pose in degrees."""
        return tuple(self.profile.ready_pose_deg)

    @property
    def joint_limits_deg(self) -> tuple[tuple[float, float], ...]:
        """Return calibrated joint limits in controlled-joint order."""
        return tuple(self.geometry.joint_limits_deg)

    def set_park_pose(self, *, update_state: bool = False) -> None:
        """Command the validated fixed park pose through the drive boundary.

        Args:
            update_state: Also synchronize USD joint-state attributes when true.
        """
        self.command_arm(
            JointPositionCommand(positions_deg=self.park_pose_deg),
            update_state=update_state,
        )

    def read_state(self, arm_id: str) -> RobotState:
        """Read the selected arm's joint state from USD drive attributes.

        Args:
            arm_id: Logical arm identifier, which must match this adapter.

        Returns:
            Timestamped joint state in radians using the profile's joint order.

        Raises:
            ValueError: If the requested arm differs from the bound arm.
            LookupError: If a configured joint or readable position is absent.
        """
        if str(arm_id).lower() != self.profile.name:
            raise ValueError(
                f"adapter for {self.profile.name!r} cannot read {arm_id!r}"
            )
        positions_deg = tuple(
            self._read_joint_position_deg(path) for path in self.arm_joint_paths
        )
        return RobotState(
            robot_id=self.robot_id,
            arm_id=self.profile.name,
            joint_names=self.profile.joint_names,
            joint_positions_rad=tuple(math.radians(value) for value in positions_deg),
            timestamp_s=time.time(),
        )

    def end_effectors(self) -> tuple[EndEffector, ...]:
        """Describe the parallel-jaw gripper exposed by the selected arm.

        Returns:
            One immutable end-effector descriptor containing the logical arm,
            Lula tool frame, and gripper type.
        """
        return (
            EndEffector(
                end_effector_id=f"yumi_{self.profile.name}_gripper",
                arm_id=self.profile.name,
                tool_frame=self.geometry.ik_frame,
                kind="parallel_jaw_gripper",
            ),
        )

    def command_joint_positions(
        self,
        arm_id: str,
        positions_rad: tuple[float, ...],
    ) -> None:
        """Command SI-unit joint targets through the validated drive adapter.

        Args:
            arm_id: Logical arm identifier, which must match this adapter.
            positions_rad: Seven joint targets in radians and profile order.

        Raises:
            ValueError: If the arm identifier or joint-vector length is invalid.
            LookupError: If the active stage is missing a controlled joint.
        """
        if str(arm_id).lower() != self.profile.name:
            raise ValueError(
                f"adapter for {self.profile.name!r} cannot command {arm_id!r}"
            )
        if len(positions_rad) != len(self.arm_joint_paths):
            raise ValueError(
                f"expected {len(self.arm_joint_paths)} joint targets, "
                f"received {len(positions_rad)}"
            )
        self.command_arm(
            JointPositionCommand(
                positions_deg=tuple(math.degrees(value) for value in positions_rad)
            )
        )

    def _read_joint_position_deg(self, path: str) -> float:
        """Read one joint state, falling back to its current drive target.

        Args:
            path: Absolute USD path of an angular joint.

        Returns:
            Joint position in degrees.

        Raises:
            LookupError: If the prim or both candidate attributes are missing.
        """
        prim = self.stage.GetPrimAtPath(path)
        if not prim:
            raise LookupError(f"Missing controlled arm joint: {path}")
        for attribute_name in (
            "state:angular:physics:position",
            "drive:angular:physics:targetPosition",
        ):
            attribute = prim.GetAttribute(attribute_name)
            value = attribute.Get() if attribute else None
            if value is not None:
                return float(value)
        raise LookupError(f"Joint has no readable position or target: {path}")
