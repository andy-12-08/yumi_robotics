"""Isaac Sim implementation of the robot-controller boundary."""

from pxr import Sdf

from pick_place.core.control import GripperPositionCommand, JointPositionCommand, RobotCommand
from pick_place.isaac.usd import set_attribute


class IsaacJointDriveController:
    """Maps technology-neutral commands to Isaac/PhysX joint drives."""

    def __init__(self, stage, arm_joint_paths, gripper_joint_paths):
        """Bind an Isaac stage and its controlled joint prim paths.

        Args:
            stage: Active USD stage containing the robot articulation.
            arm_joint_paths: Ordered paths for the seven active arm joints.
            gripper_joint_paths: Paths for the two active gripper joints.
        """
        self.stage = stage
        self.arm_joint_paths = tuple(arm_joint_paths)
        self.gripper_joint_paths = tuple(gripper_joint_paths)
        self.command_count = 0
        self.last_command = None

    def command_arm(self, command: JointPositionCommand, update_state=False):
        """Write an arm position command to the configured PhysX drives.

        Args:
            command: Joint targets and drive gains in simulation units.
            update_state: Also initialize joint state attributes when true.

        Raises:
            LookupError: If a configured arm joint prim is missing.
        """
        for path, value in zip(self.arm_joint_paths, command.positions_deg):
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                raise LookupError(f"Missing controlled arm joint: {path}")
            set_attribute(prim, "drive:angular:physics:targetPosition", float(value), Sdf.ValueTypeNames.Float)
            set_attribute(prim, "drive:angular:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
            set_attribute(prim, "drive:angular:physics:stiffness", command.stiffness, Sdf.ValueTypeNames.Float)
            set_attribute(prim, "drive:angular:physics:damping", command.damping, Sdf.ValueTypeNames.Float)
            set_attribute(prim, "drive:angular:physics:maxForce", command.maximum_force, Sdf.ValueTypeNames.Float)
            if update_state:
                set_attribute(prim, "state:angular:physics:position", float(value), Sdf.ValueTypeNames.Float)
                set_attribute(prim, "state:angular:physics:velocity", 0.0, Sdf.ValueTypeNames.Float)

    def command_gripper(self, command: GripperPositionCommand, update_state=False):
        """Write a symmetric opening command to both gripper drives.

        Args:
            command: Opening target and linear-drive gains.
            update_state: Also initialize joint state attributes when true.

        Raises:
            LookupError: If a configured gripper joint prim is missing.
        """
        for path in self.gripper_joint_paths:
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                raise LookupError(f"Missing controlled gripper joint: {path}")
            set_attribute(prim, "drive:linear:physics:stiffness", command.stiffness, Sdf.ValueTypeNames.Float)
            set_attribute(prim, "drive:linear:physics:damping", command.damping, Sdf.ValueTypeNames.Float)
            set_attribute(prim, "drive:linear:physics:maxForce", command.maximum_force, Sdf.ValueTypeNames.Float)
            set_attribute(prim, "drive:linear:physics:targetPosition", command.opening_m, Sdf.ValueTypeNames.Float)
            set_attribute(prim, "drive:linear:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
            if update_state:
                set_attribute(prim, "state:linear:physics:position", command.opening_m, Sdf.ValueTypeNames.Float)
                set_attribute(prim, "state:linear:physics:velocity", 0.0, Sdf.ValueTypeNames.Float)

    def apply(self, command: RobotCommand, update_state=False):
        """Apply one combined arm-and-gripper command and record it.

        Args:
            command: Technology-neutral robot command to execute.
            update_state: Also initialize joint state attributes when true.

        Raises:
            LookupError: If any controlled joint prim is missing.
        """
        self.command_arm(command.arm, update_state=update_state)
        self.command_gripper(command.gripper, update_state=update_state)
        self.command_count += 1
        self.last_command = command
