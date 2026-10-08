"""Isaac joint-drive commands for synchronized YuMi arms."""

from typing import Iterable

from pxr import Sdf


JOINT_ORDER = ("1", "2", "7", "3", "4", "5", "6")


def _set(prim, name: str, value, value_type) -> None:
    """Set or create one USD attribute on a joint prim.

    Args:
        prim: Joint prim that owns the attribute.
        name: Fully qualified USD attribute name.
        value: Value to author.
        value_type: Corresponding ``Sdf.ValueTypeNames`` entry.

    Returns:
        None.
    """
    attribute = prim.GetAttribute(name) or prim.CreateAttribute(name, value_type)
    attribute.Set(value)


class DualArmDriveController:
    """Apply paired position targets to both YuMi arms every frame."""

    def __init__(self, stage) -> None:
        """Bind all arm and gripper joint prims on the active stage.

        Args:
            stage: Active Isaac USD stage.

        Returns:
            None.
        """
        self.stage = stage
        self.robot = None
        self.repair_error = None

    def command_arm(
        self,
        suffix: str,
        pose_deg: Iterable[float],
        synchronize_state: bool = False,
    ) -> None:
        """Command one seven-joint arm with conservative drive gains.

        Args:
            suffix: YuMi arm suffix, ``l`` or ``r``.
            pose_deg: Seven target joint angles in degrees.

        Returns:
            None.
        """
        pose = tuple(float(value) for value in pose_deg)
        for joint, value in zip(JOINT_ORDER, pose):
            prim = self.stage.GetPrimAtPath(Sdf.Path(f"/yumi/joints/yumi_joint_{joint}_{suffix}"))
            if not prim:
                raise LookupError(f"Missing YuMi joint {joint}_{suffix}")
            _set(prim, "drive:angular:physics:targetPosition", float(value), Sdf.ValueTypeNames.Float)
            _set(prim, "drive:angular:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
            # Drive-only control is essential near contact.  Writing joint
            # state here teleports links through collision geometry and makes
            # the gripper appear to shred the housing.
            _set(prim, "drive:angular:physics:stiffness", 9000.0, Sdf.ValueTypeNames.Float)
            _set(prim, "drive:angular:physics:damping", 900.0, Sdf.ValueTypeNames.Float)
            _set(
                prim,
                "drive:angular:physics:maxForce",
                10000.0,
                Sdf.ValueTypeNames.Float,
            )
            if synchronize_state:
                _set(
                    prim,
                    "state:angular:physics:position",
                    float(value),
                    Sdf.ValueTypeNames.Float,
                )
                _set(
                    prim,
                    "state:angular:physics:velocity",
                    0.0,
                    Sdf.ValueTypeNames.Float,
                )

    def command_gripper(self, suffix: str, opening_m: float, maximum_force: float) -> None:
        """Command both fingers of one parallel-jaw gripper symmetrically.

        Args:
            suffix: YuMi gripper suffix, ``l`` or ``r``.
            opening_m: Target displacement for each jaw in metres.
            maximum_force: Drive-force limit in newtons.

        Returns:
            None.
        """
        for ending in ("joint", "joint_m"):
            self.command_gripper_joint(suffix, ending, opening_m, maximum_force)

    def command_gripper_joint(
        self, suffix: str, ending: str, target_m: float, maximum_force: float
    ) -> None:
        """Command one jaw, allowing a contact-latched asymmetric hold.

        Args:
            suffix: YuMi gripper suffix, ``l`` or ``r``.
            ending: Joint suffix, ``joint`` or ``joint_m``.
            target_m: Linear drive target in metres.
            maximum_force: Drive-force limit in newtons.

        Returns:
            None.
        """
        prim = self.stage.GetPrimAtPath(Sdf.Path(f"/yumi/joints/gripper_{suffix}_{ending}"))
        _set(
            prim,
            "drive:linear:physics:targetPosition",
            float(target_m),
            Sdf.ValueTypeNames.Float,
        )
        _set(prim, "drive:linear:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
        _set(prim, "drive:linear:physics:stiffness", 500.0, Sdf.ValueTypeNames.Float)
        _set(prim, "drive:linear:physics:damping", 40.0, Sdf.ValueTypeNames.Float)
        _set(prim, "drive:linear:physics:maxForce", float(maximum_force), Sdf.ValueTypeNames.Float)

    def command(
        self,
        left_pose: Iterable[float],
        right_pose: Iterable[float],
        opening_m: float,
        force_n: float,
        right_opening_m: float | None = None,
        left_hold_targets_m: dict[str, float] | None = None,
        synchronize_left_state: bool = False,
    ) -> None:
        """Apply one synchronized dual-arm and dual-gripper command.

        Args:
            left_pose: Seven left-arm joint targets in degrees.
            right_pose: Seven right-arm joint targets in degrees.
            opening_m: Default jaw target in metres.
            force_n: Gripper drive-force limit in newtons.
            right_opening_m: Optional independent right-gripper target.
            left_hold_targets_m: Optional contact-latched per-jaw targets.

        Returns:
            None.
        """
        self.command_arm("l", left_pose, synchronize_state=synchronize_left_state)
        self.command_arm("r", right_pose)
        if left_hold_targets_m is None:
            self.command_gripper("l", opening_m, force_n)
        else:
            for ending, target in left_hold_targets_m.items():
                self.command_gripper_joint("l", ending, target, force_n)
        self.command_gripper(
            "r", opening_m if right_opening_m is None else right_opening_m, force_n
        )
