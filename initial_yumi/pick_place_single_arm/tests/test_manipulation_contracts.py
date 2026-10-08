"""Regression tests for reusable manipulation contracts."""

import sys
import unittest
import ast
from pathlib import Path

from pydantic import ValidationError


SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from manipulation.models import (
    IkResult,
    PlacementTargetProfile,
    Pose3D,
    RigidObjectProfile,
    RobotState,
    TaskResult,
)
from manipulation.capabilities import CapabilitySelector, WorkspaceCapability
from manipulation.tasks import PickPlaceTaskRequest
from manipulation.tasks import PickPlaceProgress, PickPlaceTaskOrchestrator


IDENTITY_ROTATION = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)


class ManipulationContractTests(unittest.TestCase):
    def test_independent_example_imports_no_yumi_application(self) -> None:
        """Keep the second application independent of pick_place and Isaac."""
        path = SCRIPTS_DIR / "examples" / "portable_pick_place.py"
        tree = ast.parse(path.read_text(encoding="utf-8"))
        roots = {
            alias.name.split(".")[0]
            for node in ast.walk(tree)
            if isinstance(node, ast.Import)
            for alias in node.names
        }
        roots.update(
            node.module.split(".")[0]
            for node in ast.walk(tree)
            if isinstance(node, ast.ImportFrom) and node.module
        )
        self.assertNotIn("pick_place", roots)
        self.assertNotIn("omni", roots)
        self.assertNotIn("pxr", roots)

    def test_independent_example_builds_request(self) -> None:
        """Run the independent application without Isaac or YuMi imports."""
        from examples.portable_pick_place import build_example

        request, selected = build_example()
        self.assertEqual("mobile_manipulator", selected)
        self.assertEqual(selected, request.arm_id)

    def test_capability_selector_does_not_assume_arm_names(self) -> None:
        """Select arbitrary executors without left/right naming assumptions."""
        capabilities = (
            WorkspaceCapability(
                executor_id="gantry_a",
                qualified_points_xy_m=((0.0, 0.0),),
                anchor_xy_m=(0.0, 0.0),
            ),
            WorkspaceCapability(
                executor_id="mobile_manipulator",
                qualified_points_xy_m=((1.0, 1.0),),
                anchor_xy_m=(1.0, 1.0),
            ),
        )

        class Provider:
            def capabilities(self):
                return capabilities

        selected, details = CapabilitySelector(Provider(), 0.05).select((1.0, 1.0))
        self.assertEqual("mobile_manipulator", selected)
        self.assertEqual(["mobile_manipulator"], details["eligible_executors"])

    """Verify strict validation at reusable component boundaries."""

    def test_robot_state_requires_one_position_per_joint(self) -> None:
        """Reject a robot state whose joint vectors have different lengths."""
        with self.assertRaises(ValidationError):
            RobotState(
                robot_id="yumi",
                arm_id="left",
                joint_names=("joint_1", "joint_2"),
                joint_positions_rad=(0.0,),
                timestamp_s=1.0,
            )

    def test_successful_ik_requires_a_solution(self) -> None:
        """Reject a successful IK result that omits joint positions."""
        with self.assertRaises(ValidationError):
            IkResult(succeeded=True)

    def test_successful_task_requires_completed_status(self) -> None:
        """Reject success paired with a failed terminal status."""
        with self.assertRaises(ValidationError):
            TaskResult(task_id="trial", status="failed", succeeded=True)

    def test_pose_contract_is_immutable(self) -> None:
        """Prevent adapters from mutating a pose after validation."""
        pose = Pose3D(
            frame="world",
            position_m=(0.1, 0.2, 0.3),
            rotation=IDENTITY_ROTATION,
        )
        with self.assertRaises(ValidationError):
            pose.position_m = (0.0, 0.0, 0.0)

    def test_pick_place_request_is_robot_independent(self) -> None:
        """Represent transfer intent without importing Isaac or YuMi types."""
        source = Pose3D(
            frame="workcell",
            position_m=(0.1, 0.2, 0.3),
            rotation=IDENTITY_ROTATION,
        )
        target = source.model_copy(update={"position_m": (0.4, 0.5, 0.3)})
        request = PickPlaceTaskRequest(
            object_id="part_1",
            source_pose=source,
            target_pose=target,
        )
        self.assertIsNone(request.arm_id)
        self.assertEqual("part_1", request.object_id)

    def test_second_object_profile_uses_the_shared_contract(self) -> None:
        """Validate an alternate object without enabling it for YuMi."""
        profile = RigidObjectProfile(
            object_id="red_rectangular_part",
            shape="box",
            dimensions_m=(0.040, 0.025, 0.020),
            mass_kg=0.030,
            color_rgb=(0.8, 0.1, 0.1),
            static_friction=0.9,
            dynamic_friction=0.7,
            contact_offset_m=0.0005,
            perception_label="chromatic_red_box",
        )
        self.assertEqual((0.040, 0.025, 0.020), profile.dimensions_m)

    def test_second_target_profile_uses_the_shared_contract(self) -> None:
        """Validate an alternate target without enabling YuMi execution."""
        target = PlacementTargetProfile(
            target_id="inspection_tray",
            pose=Pose3D(
                frame="workcell",
                position_m=(0.25, 0.40, 0.02),
                rotation=IDENTITY_ROTATION,
            ),
            position_tolerance_m=0.010,
            marker_half_size_m=0.020,
            marker_color_rgb=(1.0, 0.7, 0.0),
        )
        self.assertEqual("inspection_tray", target.target_id)

    def test_orchestrator_classifies_backend_independent_progress(self) -> None:
        """Select recovery without importing Isaac or YuMi implementations."""
        transition = PickPlaceTaskOrchestrator().next_transition(
            PickPlaceProgress(
                running=True,
                done=False,
                was_running=True,
                ready_for_run=False,
                started=True,
                runtime_allowed=True,
                recovery_active=True,
                frame=42,
                attempt=2,
            )
        )
        self.assertEqual("recover", transition.step)


if __name__ == "__main__":
    unittest.main()
