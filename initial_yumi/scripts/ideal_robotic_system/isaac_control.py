"""Isaac Sim implementation of the robot-controller boundary."""

from pxr import Sdf

from .control import GripperPositionCommand, JointPositionCommand, RobotCommand


def _set_attr(prim, name, value, type_name=None):
    attribute = prim.GetAttribute(name)
    if not attribute and type_name is not None:
        attribute = prim.CreateAttribute(name, type_name)
    if attribute:
        attribute.Set(value)


class IsaacJointDriveController:
    """Maps technology-neutral commands to Isaac/PhysX joint drives."""

    def __init__(self, stage, arm_joint_paths, gripper_joint_paths):
        self.stage = stage
        self.arm_joint_paths = tuple(arm_joint_paths)
        self.gripper_joint_paths = tuple(gripper_joint_paths)
        self.command_count = 0
        self.last_command = None

    def command_arm(self, command: JointPositionCommand, update_state=False):
        for path, value in zip(self.arm_joint_paths, command.positions_deg):
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                raise LookupError(f"Missing controlled arm joint: {path}")
            _set_attr(prim, "drive:angular:physics:targetPosition", float(value), Sdf.ValueTypeNames.Float)
            _set_attr(prim, "drive:angular:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
            _set_attr(prim, "drive:angular:physics:stiffness", command.stiffness, Sdf.ValueTypeNames.Float)
            _set_attr(prim, "drive:angular:physics:damping", command.damping, Sdf.ValueTypeNames.Float)
            _set_attr(prim, "drive:angular:physics:maxForce", command.maximum_force, Sdf.ValueTypeNames.Float)
            if update_state:
                _set_attr(prim, "state:angular:physics:position", float(value), Sdf.ValueTypeNames.Float)
                _set_attr(prim, "state:angular:physics:velocity", 0.0, Sdf.ValueTypeNames.Float)

    def command_gripper(self, command: GripperPositionCommand, update_state=False):
        for path in self.gripper_joint_paths:
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                raise LookupError(f"Missing controlled gripper joint: {path}")
            _set_attr(prim, "drive:linear:physics:stiffness", command.stiffness, Sdf.ValueTypeNames.Float)
            _set_attr(prim, "drive:linear:physics:damping", command.damping, Sdf.ValueTypeNames.Float)
            _set_attr(prim, "drive:linear:physics:maxForce", command.maximum_force, Sdf.ValueTypeNames.Float)
            _set_attr(prim, "drive:linear:physics:targetPosition", command.opening_m, Sdf.ValueTypeNames.Float)
            _set_attr(prim, "drive:linear:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
            if update_state:
                _set_attr(prim, "state:linear:physics:position", command.opening_m, Sdf.ValueTypeNames.Float)
                _set_attr(prim, "state:linear:physics:velocity", 0.0, Sdf.ValueTypeNames.Float)

    def apply(self, command: RobotCommand, update_state=False):
        self.command_arm(command.arm, update_state=update_state)
        self.command_gripper(command.gripper, update_state=update_state)
        self.command_count += 1
        self.last_command = command
