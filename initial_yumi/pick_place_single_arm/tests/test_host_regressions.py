"""Host-side regression tests for production configuration and decisions."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace


PROJECT_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = PROJECT_ROOT / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from connector.client import _write_command, format_response
from connector.models import ConnectorRequest
from pick_place.arm_profile import get_arm_profile
from pick_place.configuration import load_production_config, validate_production_resources
from pick_place.core.perception import ObjectObservation, ObservationPolicy, validate_observation
from pick_place.core.camera_perception import (
    CameraFrame,
    PoseDetection,
    RgbdCameraPerception,
    RgbdStabilizationConfig,
)
from pick_place.core.planning import CollisionPreflightPolicy, TcpTrajectorySample, validate_tcp_trajectory
from pick_place.core.link_collision import (
    LinkCollisionPolicy,
    LinkGeometrySample,
    LinkSphere,
    validate_link_trajectory,
)
from pick_place.core.supervisor import SupervisorMode, SupervisorPolicy, TaskSupervisor
from atomic_json import write_json_atomic
from pick_place.isaac.render_freshness import rendering_sequence
from pick_place.reporting import ReportConfig, ResultReporter
from pick_place.verification import TaskVerifier, VerificationPolicy
from pick_place.workspace import (
    interior_qualified_spawn_points_xy_m,
    is_qualified_spawn_xy_m,
    select_arm_for_cube_xy_m,
)


class ConfigurationTests(unittest.TestCase):
    """Protect the authoritative production configuration and resources."""

    def test_configuration_and_resources_are_valid(self) -> None:
        """Load the configuration and resolve every required repository asset."""
        config = load_production_config()
        resources = validate_production_resources()

        self.assertEqual(config.schema_version, 1)
        self.assertEqual(set(resources), {"configuration", "right_workspace", "left_workspace", "yumi_urdf"})
        self.assertTrue(all(Path(path).is_file() for path in resources.values()))

    def test_arm_profiles_preserve_validated_asymmetry(self) -> None:
        """Build complete, distinct profiles for both validated YuMi arms."""
        right = get_arm_profile("right")
        left = get_arm_profile("left")

        self.assertEqual(len(right.joint_names), 7)
        self.assertEqual(len(left.joint_names), 7)
        self.assertTrue(all(path.endswith("_r") for path in right.joint_names))
        self.assertTrue(all(path.endswith("_l") for path in left.joint_names))
        self.assertLess(right.initial_cube_xy_m[1], 0.0)
        self.assertGreater(left.initial_cube_xy_m[1], 0.0)
        self.assertNotEqual(right.pick_gripper_base_rotation, left.pick_gripper_base_rotation)


class WorkspaceTests(unittest.TestCase):
    """Protect qualified-interior sampling and automatic arm selection."""

    def test_interior_points_are_qualified(self) -> None:
        """Ensure production sampling cannot return an unqualified boundary point."""
        for arm in ("right", "left"):
            points = interior_qualified_spawn_points_xy_m(arm)
            self.assertTrue(points)
            self.assertTrue(all(is_qualified_spawn_xy_m(arm, point) for point in points))

    def test_home_side_points_select_expected_arm(self) -> None:
        """Select the right and left arms for their validated home-side anchors."""
        config = load_production_config()
        self.assertEqual(select_arm_for_cube_xy_m(config.arms.right.initial_cube_xy_m)[0], "right")
        self.assertEqual(select_arm_for_cube_xy_m(config.arms.left.initial_cube_xy_m)[0], "left")

    def test_point_outside_both_workspaces_is_rejected(self) -> None:
        """Reject a cube location unsupported by either measured workspace."""
        with self.assertRaises(ValueError):
            select_arm_for_cube_xy_m((10.0, 10.0))


class ConnectorTests(unittest.TestCase):
    """Protect connector request validation and concise CLI responses."""

    def test_run_file_requires_script(self) -> None:
        """Reject an executable request that omits its script path."""
        with self.assertRaises(ValueError):
            ConnectorRequest(project_root=PROJECT_ROOT, action="run_file")

    def test_submission_summary_exposes_arm_and_cube(self) -> None:
        """Keep concise terminal output limited to production submission fields."""
        response = {
            "ok": True,
            "task": {
                "path": "run_pick_place.py",
                "result": {
                    "submission": {
                        "message": "Production cycle submitted",
                        "arm": "right",
                        "initial_cube_xy_m": [0.34, -0.185],
                        "internal_detail": "hidden",
                    }
                },
            },
        }

        summary = format_response(response, "run_file", None, verbose=False)

        self.assertEqual(summary["arm"], "right")
        self.assertEqual(summary["initial_cube_xy_m"], [0.34, -0.185])
        self.assertNotIn("internal_detail", summary)

    def test_atomic_command_writer_replaces_complete_payload(self) -> None:
        """Publish one complete connector command without temporary residue."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "command.json"
            payload = {"id": "command-1", "action": "status"}

            _write_command(path, payload, timeout_s=1.0)

            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), payload)
            self.assertEqual(list(path.parent.glob("*.tmp")), [])


class SafetyDecisionTests(unittest.TestCase):
    """Protect technology-neutral observation and trajectory decisions."""

    def test_valid_observation_is_accepted(self) -> None:
        """Accept fresh, confident object evidence inside the configured bounds."""
        observation = ObjectObservation(
            object_id="cube",
            position_m=(0.34, -0.185, 0.0175),
            orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
            frame_id="yumi_base",
            timestamp_s=100.0,
            confidence=1.0,
            source="test",
        )
        policy = ObservationPolicy(
            expected_frame_id="yumi_base",
            maximum_age_s=0.5,
            minimum_confidence=0.9,
            workspace_x_m=(0.0, 1.0),
            workspace_y_m=(-1.0, 1.0),
            workspace_z_m=(0.0, 0.2),
        )

        self.assertTrue(validate_observation(observation, policy, now_s=100.1).allowed)

    def test_unsafe_tcp_height_is_rejected(self) -> None:
        """Reject a TCP trajectory sample below the table-clearance limit."""
        sample = TcpTrajectorySample(segment="approach", fraction=0.5, position_m=(0.3, 0.0, 0.01))
        policy = CollisionPreflightPolicy(minimum_tcp_z_m=0.02, samples_per_segment=2)

        report = validate_tcp_trajectory([sample], policy)

        self.assertFalse(report.allowed)
        self.assertEqual(report.reason, "tcp_table_clearance_violation")

    def test_camera_generation_resets_stabilization(self) -> None:
        """Discard partial temporal batches after a camera reposition."""
        class FrameSource:
            def __init__(self) -> None:
                self.generation = 1

            def capture(self) -> CameraFrame:
                return CameraFrame(
                    frame_id="world",
                    timestamp_s=100.0,
                    color=None,
                    depth=None,
                    camera_info={"camera_generation": self.generation},
                )

        class Estimator:
            def estimate(self, object_id: str, _frame: CameraFrame) -> PoseDetection:
                return PoseDetection(
                    object_id=object_id,
                    position_m=(0.3, 0.0, 0.0175),
                    orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
                    confidence=1.0,
                )

        source = FrameSource()
        perception = RgbdCameraPerception(
            source,
            Estimator(),
            RgbdStabilizationConfig(samples=2),
        )
        with self.assertRaisesRegex(LookupError, "collecting 1/2"):
            perception.observe("cube")
        source.generation = 2
        with self.assertRaisesRegex(LookupError, "collecting 1/2"):
            perception.observe("cube")

    def test_link_collision_reports_table_violation(self) -> None:
        """Identify the first robot link that violates table clearance."""
        samples = [LinkGeometrySample(
            segment="approach",
            fraction=0.5,
            links=(LinkSphere(
                link_name="tool_link",
                center_m=(0.3, 0.0, 0.02),
                radius_m=0.02,
            ),),
        )]

        report = validate_link_trajectory(
            samples,
            LinkCollisionPolicy(minimum_clearance_m=0.005),
        )

        self.assertFalse(report.allowed)
        self.assertEqual(report.reason, "link_table_clearance_violation")
        self.assertEqual(report.link_a, "tool_link")

    def test_link_collision_accepts_separated_geometry(self) -> None:
        """Accept link samples with adequate table and self clearance."""
        samples = [LinkGeometrySample(
            segment="transport",
            fraction=0.5,
            links=(
                LinkSphere(link_name="link_a", center_m=(0.0, 0.0, 0.2), radius_m=0.02),
                LinkSphere(link_name="link_b", center_m=(0.2, 0.0, 0.2), radius_m=0.02),
            ),
        )]

        report = validate_link_trajectory(samples, LinkCollisionPolicy())

        self.assertTrue(report.allowed)
        self.assertGreater(report.minimum_clearance_m, 0.0)


class VerificationTests(unittest.TestCase):
    """Protect physical-grasp and placement retry classifications."""

    @staticmethod
    def _verifier(cube, metrics, placement_error):
        """Return a verifier backed by deterministic geometry evidence."""
        monitor = SimpleNamespace(
            geometry=SimpleNamespace(cube_prim_path="/World/Cube"),
            world_translation=lambda _stage, _path: cube,
            metrics=lambda _stage: metrics,
            placement_error_m=lambda _stage, _target: placement_error,
        )
        policy = VerificationPolicy(
            close_check_frame=10,
            lift_check_frame=20,
            maximum_pad_distance_m=0.03,
            maximum_finger_imbalance_m=0.01,
            minimum_lifted_cube_z_m=0.06,
            placement_tolerance_m=0.015,
            near_target_recovery_radius_m=0.04,
        )
        return TaskVerifier(policy, monitor)

    def test_missing_cube_requests_retry(self) -> None:
        """Request recovery when the cube cannot be found in the scene."""
        verifier = self._verifier(None, {}, None)
        retry, reason = verifier.should_retry(None, "lift", 30, (0.43, 0.03))
        self.assertTrue(retry)
        self.assertEqual(reason, "missing_cube")

    def test_near_target_precision_failure_requests_retry(self) -> None:
        """Distinguish a recoverable near-target miss from task success."""
        verifier = self._verifier(
            (0.45, 0.03, 0.0175),
            {"cube_to_pad_m": 0.10, "finger_imbalance_m": 0.0},
            0.02,
        )
        retry, reason = verifier.should_retry(None, "final_settle", 100, (0.43, 0.03))
        self.assertTrue(retry)
        self.assertEqual(reason, "near_target_but_outside_precision_tolerance")


class SupervisorTests(unittest.TestCase):
    """Protect legal lifecycle transitions and bounded execution."""

    def test_successful_lifecycle(self) -> None:
        """Transition an initialized task through ready, running, and succeeded."""
        supervisor = TaskSupervisor(SupervisorPolicy(maximum_execution_frames=10, maximum_attempts=2))
        supervisor.ready()
        supervisor.start()
        supervisor.succeed()
        self.assertEqual(supervisor.mode, SupervisorMode.SUCCEEDED)

    def test_runtime_limit_faults(self) -> None:
        """Record a fault when execution exceeds its configured frame budget."""
        supervisor = TaskSupervisor(SupervisorPolicy(maximum_execution_frames=10, maximum_attempts=2))
        self.assertFalse(supervisor.check_runtime(frame=11, attempt=1))
        self.assertEqual(supervisor.mode, SupervisorMode.FAULTED)
        self.assertEqual(supervisor.faults[0].code, "execution_timeout")


class PersistenceTests(unittest.TestCase):
    """Protect atomic JSON persistence used by production runtime evidence."""

    def test_atomic_json_round_trip(self) -> None:
        """Write and decode a complete JSON document without temporary residue."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "result.json"
            write_json_atomic(path, {"ok": True, "value": 7})
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), {"ok": True, "value": 7})
            self.assertEqual(list(path.parent.glob("*.tmp")), [])

    def test_isaac_rational_render_sequence(self) -> None:
        """Normalize Isaac's rational render-time metadata exactly."""
        sequence = rendering_sequence({
            "rendering_frame": {
                "referenceTimeNumerator": 29_246_466_666_666,
                "referenceTimeDenominator": 1_000_000_000,
            }
        })
        self.assertIsNotNone(sequence)
        self.assertGreater(sequence, rendering_sequence({"rendering_frame": 0}))


class ReportingTests(unittest.TestCase):
    """Protect the stable production-result schema."""

    def test_report_contains_terminal_and_safety_evidence(self) -> None:
        """Build a JSON-compatible report containing required audit fields."""
        dumpable = SimpleNamespace(model_dump=lambda *args, **kwargs: {"ok": True})
        supervisor = TaskSupervisor(
            SupervisorPolicy(maximum_execution_frames=100, maximum_attempts=3)
        )
        supervisor.ready()
        supervisor.start()
        controller = SimpleNamespace(
            run_id="run-1", frame=42, attempt=1, initial_cube_xy=[0.2, -0.1],
            experiment_conditions={}, camera_warmup_frame=24,
            camera_position=[0.65, -0.1, 1.2], camera_look_at=[0.2, -0.1, 0.0175],
            camera_errors=[], planning_startup_errors=[], perception_calibration=dumpable,
            observations=[], planner_mode="test", planner_details={}, cell_safety_state=dumpable,
            safety_events=[], robot_controller=SimpleNamespace(command_count=12),
            collision_preflight_reports=[], link_collision_reports=[], dynamic_limit_reports=[],
            supervisor=supervisor, attempts=[], samples=[],
        )
        config = ReportConfig(
            output_path=Path("unused.json"), arm_name="right", max_attempts=3,
            place_xy=[0.43, 0.03], place_tolerance_m=0.015,
            workspace_x=[0.0, 1.0], workspace_y=[-1.0, 1.0],
            pickup_workspace_x=[0.0, 1.0], pickup_workspace_y=[-1.0, 0.0],
            validated_pickup_area={}, camera_path="/World/Camera",
            camera_resolution=(1920, 1440), camera_frequency_hz=20.0,
            camera_focal_length_mm=2.7, camera_warmup_frames=24,
            observation_policy=dumpable, safety_policy=SimpleNamespace(
                joint_limits_deg=[], gripper_limits_m=(0.0, 0.02),
                max_joint_step_deg=1.0, max_gripper_step_m=0.001,
            ), collision_policy=dumpable, link_collision_policy=dumpable,
            dynamic_policy=dumpable,
            supervisor_policy=SupervisorPolicy(maximum_execution_frames=100, maximum_attempts=3),
            task_sequence=SimpleNamespace(config=SimpleNamespace(
                control_period_s=1 / 60, phase_durations_s=(1.0, 2.0),
            )),
        )

        report = ResultReporter(config).build(
            controller, True, None, (0.43, 0.03, 0.0175), 0.1, 0.0,
        )

        self.assertTrue(report["passed"])
        self.assertEqual(report["run_id"], "run-1")
        self.assertEqual(report["supervisor"]["mode"], "running")
        self.assertEqual(report["robot_command_count"], 12)


if __name__ == "__main__":
    unittest.main()
