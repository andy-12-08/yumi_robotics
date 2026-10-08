"""Construct the Isaac services required by one selected YuMi arm."""

import math
from pathlib import Path
from typing import Any, Literal

import numpy as np
from pydantic import BaseModel, ConfigDict
from manipulation.models import PlacementTargetProfile, RigidObjectProfile

from pick_place.configuration import PickPlaceConfig
from pick_place.core.control import GripperPositionCommand
from pick_place.core.task_sequence import PickPlaceSequence, SequenceConfig
from pick_place.kinematics import axis_angle_rotation
from pick_place.motion import CumotionPickPlaceSequence
from pick_place.policies import (
    VerificationTiming,
    build_collision_preflight_policy,
    build_dynamic_limit_policy,
    build_link_collision_policy,
    build_observation_policy,
    build_safety_policy,
    build_supervisor_policy,
    build_verification_policy,
)
from pick_place.reporting import ReportConfig, ResultReporter
from pick_place.verification import TaskVerifier
from pick_place.isaac import collision as collision_checks
from pick_place.isaac.camera import CameraConfig, RgbdCameraManager
from pick_place.isaac.camera_defaults import (
    CAMERA_FOCAL_LENGTH_MM,
    CAMERA_FREQUENCY_HZ,
    CAMERA_ORIENTATION_WXYZ,
    CAMERA_PATH,
    CAMERA_RESIDUAL_MAXIMUM_SUPPORT_DISTANCE_M,
    CAMERA_RESIDUAL_NEIGHBOUR_COUNT,
    CAMERA_RESOLUTION,
    CAMERA_UP_AXIS,
    CAMERA_WARMUP_FRAMES,
    CAMERA_MAX_STARTUP_FRAMES,
    CAMERA_WORLD_XY_AFFINE,
    CAMERA_WORLD_XY_OFFSET,
    CAMERA_WORLD_XY_RESIDUAL_AFFINE,
    CAMERA_WORLD_XY_RESIDUAL_KNOTS,
    CAMERA_WORLD_XY_SCALE,
    RGBD_MINIMUM_COLOR_SIMILARITY,
    RGBD_MINIMUM_GREEN_BLUE_RATIO,
    RGBD_MINIMUM_SATURATION,
    RGBD_TARGET_RGB,
    RGBD_XY_CALIBRATION_M,
)
from pick_place.isaac.grasp import GraspGeometry, GraspMonitor
from pick_place.isaac.ik import IkPlannerConfig, LulaIkPlanner
from pick_place.isaac.perception import PerceptionConfig, PerceptionFactory
from pick_place.isaac.recovery import RecoveryConfig, RecoveryCoordinator
from pick_place.isaac.scene import RigidObjectSceneAdapter, RigidObjectSceneConfig
from pick_place.isaac.service_adapters import LulaIkPlannerAdapter
from pick_place.isaac.task_planning import PickPlacePlanComposer, TaskPlanningConfig
from pick_place.isaac.yumi_robot import YumiRobotDefinition


class ControllerFactoryInputs(BaseModel):
    """Validated inputs needed to construct arm-specific Isaac services."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    arm_name: Literal["left", "right"]
    robot_definition: YumiRobotDefinition
    config: PickPlaceConfig
    object_profile: RigidObjectProfile
    target_profile: PlacementTargetProfile
    runtime_state: Any
    output_path: Path
    yumi_urdf_path: Path
    lula_descriptor_path: Path
    lula_tcp_urdf_path: Path
    workspace_x_m: tuple[float, float]
    workspace_y_m: tuple[float, float]
    pickup_workspace_x_m: tuple[float, float]
    pickup_workspace_y_m: tuple[float, float]
    validated_pickup_area: dict[str, Any]
    planner_mode: str


class ControllerServices(BaseModel):
    """Own the configured services and policies used by one controller."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    task_sequence: Any
    scene: RigidObjectSceneAdapter
    grasp_monitor: GraspMonitor
    ik_planner: Any
    camera_manager: RgbdCameraManager
    perception_factory: PerceptionFactory
    recovery_coordinator: RecoveryCoordinator
    observation_policy: Any
    supervisor_policy: Any
    safety_policy: Any
    collision_preflight_policy: Any
    dynamic_limit_policy: Any
    link_collision_policy: Any
    plan_composer: PickPlacePlanComposer
    link_collision_context: Any
    task_verifier: TaskVerifier
    result_reporter: ResultReporter


class ControllerFactory:
    """Build one behavior-equivalent service graph from validated inputs."""

    def __init__(self, inputs: ControllerFactoryInputs) -> None:
        """Store immutable inputs for deterministic service construction.

        Args:
            inputs: Arm selection, repository paths, workspaces, and config.
        """
        self.inputs = inputs
        self.shared = inputs.config.shared
        self.profile = inputs.robot_definition.profile
        self.geometry = inputs.robot_definition.geometry
        self.object_profile = inputs.object_profile
        self.target_profile = inputs.target_profile

    def _task_sequence(self) -> Any:
        """Build the deterministic contact-phase command sequence.

        Returns:
            Pick/place sequence configured with arm-specific approach and
            descent timing plus shared gripper targets and phase durations.
        """
        sequence = self.shared.task_sequence
        gripper = self.shared.gripper
        base = PickPlaceSequence(SequenceConfig(
            approach_frames=self.profile.approach_frames,
            descend_frames=self.profile.descend_frames,
            settle_open_frames=sequence.settle_open_frames,
            close_frames=sequence.close_frames,
            lift_frames=sequence.lift_frames,
            transport_frames=sequence.transport_frames,
            lower_frames=sequence.lower_frames,
            place_hold_frames=sequence.place_hold_frames,
            release_frames=sequence.release_frames,
            retreat_frames=sequence.retreat_frames,
            final_settle_frames=sequence.final_settle_frames,
            gripper_open=gripper.open_m,
            gripper_closed=gripper.closed_m,
            gripper_place_release=gripper.place_release_m,
            control_period_s=sequence.control_period_s,
        ))
        return CumotionPickPlaceSequence(base)

    def _grasp_rotations(self) -> tuple[Any, ...]:
        """Build deterministic upright-first grasp-orientation candidates.

        Each configured tilt is rotated through every configured azimuth while
        the validated upright orientation remains the first candidate.

        Returns:
            Candidate name, rotation matrix, tilt, and azimuth tuples in the
            order the IK planner should evaluate them.
        """
        base = np.asarray(self.profile.pick_gripper_base_rotation, dtype=float)
        candidates = [("upright", tuple(map(tuple, base.tolist())), 0.0, 0.0)]
        for angle_deg in self.shared.planning.adaptive_pick_tilt_angles_deg:
            for azimuth_deg in self.shared.planning.adaptive_pick_tilt_azimuths_deg:
                azimuth = math.radians(azimuth_deg)
                axis = [math.cos(azimuth), math.sin(azimuth), 0.0]
                rotation = axis_angle_rotation(axis, math.radians(angle_deg)) @ base
                candidates.append((
                    f"tilt_{angle_deg:g}deg_{azimuth_deg:g}az",
                    tuple(map(tuple, rotation.tolist())),
                    angle_deg,
                    azimuth_deg,
                ))
        return tuple(candidates)

    def _ik_planner(self) -> Any:
        """Build a Lula IK planner for the selected arm and physical TCP.

        Returns:
            Planner configured with arm joints, limits, tolerances, generated
            asset paths, and the shared runtime solver cache.
        """
        ik = self.shared.ik
        geometry = self.geometry
        inactive_grippers = (
            "gripper_r_joint", "gripper_r_joint_m",
            "gripper_l_joint", "gripper_l_joint_m",
        )
        planner = LulaIkPlanner(IkPlannerConfig(
            descriptor_version=f"yumi-{self.inputs.arm_name}-arm-physical-tcp-aligned-base-v2",
            descriptor_path=self.inputs.lula_descriptor_path,
            source_urdf_path=self.inputs.yumi_urdf_path,
            tcp_urdf_path=self.inputs.lula_tcp_urdf_path,
            active_joint_names=geometry.active_urdf_joint_names,
            fixed_joint_values=tuple(
                [(joint, 0.0) for joint in geometry.inactive_urdf_joint_names]
                + [(joint, 0.025) for joint in inactive_grippers]
            ),
            ready_pose_deg=self.profile.ready_pose_deg,
            joint_limits_deg=geometry.joint_limits_deg,
            tcp_frame=geometry.ik_frame,
            tcp_parent_frame=f"gripper_{geometry.active_suffix}_base",
            tcp_offset_m=ik.tcp_local_offset_m,
            root_prim_path="/yumi/world/yumi_base_link",
            max_iterations=ik.maximum_iterations,
            step_limit_rad=ik.step_limit_rad,
            damping=ik.damping,
            orientation_weight_m_per_rad=ik.orientation_weight_m_per_rad,
            position_tolerance_m=ik.position_tolerance_m,
            orientation_tolerance_rad=ik.orientation_tolerance_rad,
            pickup_fallback_tolerance_m=ik.pickup_fallback_tolerance_m,
            other_fallback_tolerance_m=ik.other_fallback_tolerance_m,
            maximum_stable_deviation_deg=(
                float("inf")
                if ik.maximum_stable_deviation_deg is None
                else ik.maximum_stable_deviation_deg
            ),
        ), self.inputs.runtime_state)
        return LulaIkPlannerAdapter(planner)

    def _camera_services(self) -> tuple[Any, Any, Any]:
        """Build camera ownership, RGB-D perception, and recovery services.

        Returns:
            Camera manager, perception facade, and recovery coordinator sharing
            the selected arm's calibrated camera geometry and runtime state.
        """
        camera_runtime = self.shared.camera
        manager = RgbdCameraManager(CameraConfig(
            arm_name=self.inputs.arm_name,
            prim_path=CAMERA_PATH,
            resolution=CAMERA_RESOLUTION,
            frequency_hz=CAMERA_FREQUENCY_HZ,
            focal_length_mm=CAMERA_FOCAL_LENGTH_MM,
            up_axis=tuple(CAMERA_UP_AXIS),
            orientation_wxyz=(
                tuple(CAMERA_ORIENTATION_WXYZ)
                if CAMERA_ORIENTATION_WXYZ is not None else None
            ),
            near_clip_m=camera_runtime.near_clip_m,
            far_clip_m=camera_runtime.far_clip_m,
        ), self.inputs.runtime_state)
        perception = self.shared.perception
        factory = PerceptionFactory(PerceptionConfig(
            object_size_m=self.object_profile.dimensions_m[2],
            target_rgb=tuple(
                self.object_profile.color_rgb if RGBD_TARGET_RGB is None else RGBD_TARGET_RGB
            ),
            minimum_pixels=perception.minimum_pixels,
            minimum_color_similarity=RGBD_MINIMUM_COLOR_SIMILARITY,
            minimum_saturation=RGBD_MINIMUM_SATURATION,
            minimum_green_blue_ratio=RGBD_MINIMUM_GREEN_BLUE_RATIO,
            xy_calibration_m=RGBD_XY_CALIBRATION_M,
            world_xy_scale=CAMERA_WORLD_XY_SCALE,
            world_xy_offset=CAMERA_WORLD_XY_OFFSET,
            world_xy_affine=CAMERA_WORLD_XY_AFFINE,
            world_xy_residual_affine=CAMERA_WORLD_XY_RESIDUAL_AFFINE,
            world_xy_residual_knots=CAMERA_WORLD_XY_RESIDUAL_KNOTS,
            residual_neighbour_count=CAMERA_RESIDUAL_NEIGHBOUR_COUNT,
            residual_maximum_support_distance_m=CAMERA_RESIDUAL_MAXIMUM_SUPPORT_DISTANCE_M,
            maximum_association_distance_m=self.shared.maximum_camera_association_distance_m,
            detection_roi_half_width_m=self.shared.camera_detection_roi_half_width_m,
            stabilization_samples=perception.stabilization_samples,
            upper_field_stabilization_samples=perception.upper_field_stabilization_samples,
            upper_field_y_m=self.profile.camera_upper_field_y_m,
        ))
        recovery = RecoveryCoordinator(RecoveryConfig(
            warmup_frames=CAMERA_WARMUP_FRAMES,
            maximum_startup_frames=CAMERA_MAX_STARTUP_FRAMES,
        ), manager, factory)
        return manager, factory, recovery

    def create(self) -> ControllerServices:
        """Compose every policy and service required by one arm controller.

        Returns:
            Immutable service bundle containing planning, perception, safety,
            verification, recovery, execution, reporting, and lifecycle objects.

        Side Effects:
            Generates IK/cuMotion configuration assets when required and binds
            collaborators that share the process-wide runtime state.
        """
        geometry = self.geometry
        cube = self.object_profile
        sequence = self._task_sequence()
        observation_policy = build_observation_policy(
            self.inputs.workspace_x_m, self.inputs.workspace_y_m
        )
        supervisor_policy = build_supervisor_policy(self.shared.planning)
        safety_policy = build_safety_policy(self.shared.safety, geometry.joint_limits_deg)
        collision_policy = build_collision_preflight_policy(self.shared.collision)
        dynamic_policy = build_dynamic_limit_policy(
            self.shared.dynamics, sequence.config.control_period_s
        )
        link_policy = build_link_collision_policy(
            self.shared.collision, geometry.active_collision_frames,
            geometry.active_suffix,
        )
        scene = RigidObjectSceneAdapter(RigidObjectSceneConfig(
            robot_root_path="/yumi",
            object_path="/World/Hold_Test_Cube_35mm",
            contact_material_path="/World/yumi_gripper_hold_physics_material",
            visual_material_path="/World/YumiCubeVisualMaterial",
            ground_path="/World/defaultGroundPlane",
            finger_collider_paths=geometry.finger_collider_paths,
            object_dimensions_m=cube.dimensions_m,
            object_mass_kg=cube.mass_kg,
            object_color_rgb=cube.color_rgb,
            static_friction=cube.static_friction,
            dynamic_friction=cube.dynamic_friction,
            contact_offset_m=cube.contact_offset_m,
        ))
        grasp_monitor = GraspMonitor(GraspGeometry(
            cube_prim_path="/World/Hold_Test_Cube_35mm",
            finger_prim_paths=geometry.finger_link_paths,
            local_x_mid_m=geometry.grasp_local_x_mid_m,
            local_y_mid_m=geometry.grasp_local_y_mid_m,
            local_tip_z_m=geometry.grasp_local_tip_z_m,
            local_body_z_m=geometry.grasp_local_body_z_m,
        ))
        ik_planner = self._ik_planner()
        camera_manager, perception_factory, recovery = self._camera_services()
        plan_composer = PickPlacePlanComposer(TaskPlanningConfig(
            planner_mode=self.inputs.planner_mode,
            tcp_frame=geometry.ik_frame,
            minimum_vertical_clearance_m=self.profile.minimum_vertical_clearance_m,
            contact_settle_offset_m=self.shared.ik.contact_settle_offset_m,
            grasp_xy_correction_m=self.shared.ik.grasp_xy_correction_m,
            place_xy_correction_m=self.profile.tcp_place_xy_correction_m,
            place_above_seed_deg=self.profile.validated_place_above_seed_deg,
            place_seed_deg=self.profile.validated_place_seed_deg,
            place_rotation=self.profile.pick_gripper_base_rotation,
            joint_limits_deg=geometry.joint_limits_deg,
            descent_step_m=self.shared.ik.descent_step_m,
            orientations=self._grasp_rotations(),
        ), ik_planner)
        body_spheres = tuple(
            (sphere.center_m, sphere.radius_m)
            for sphere in geometry.body_collision_spheres
        )
        link_context = collision_checks.LinkCollisionContext(
            solver=ik_planner,
            frame_names=geometry.active_collision_frames,
            frame_radii_m=geometry.active_collision_radii_m,
            policy=link_policy,
            world_translation=grasp_monitor.world_translation,
            parked_paths=geometry.parked_collision_paths,
            parked_radii_m=geometry.parked_collision_radii_m,
            body_spheres=body_spheres,
        )
        timing = VerificationTiming(
            approach_frames=sequence.config.approach_frames,
            descend_frames=sequence.config.descend_frames,
            settle_open_frames=sequence.config.settle_open_frames,
            close_frames=sequence.config.close_frames,
            lift_frames=sequence.config.lift_frames,
        )
        verifier = TaskVerifier(
            build_verification_policy(
                self.shared.verification,
                timing,
                self.target_profile.position_tolerance_m,
            ),
            grasp_monitor,
        )
        reporter = ResultReporter(ReportConfig(
            output_path=self.inputs.output_path,
            arm_name=self.inputs.arm_name,
            max_attempts=self.shared.planning.maximum_attempts,
            place_xy=list(self.target_profile.pose.position_m[:2]),
            place_tolerance_m=self.target_profile.position_tolerance_m,
            target_id=self.target_profile.target_id,
            workspace_x=list(self.inputs.workspace_x_m),
            workspace_y=list(self.inputs.workspace_y_m),
            pickup_workspace_x=list(self.inputs.pickup_workspace_x_m),
            pickup_workspace_y=list(self.inputs.pickup_workspace_y_m),
            validated_pickup_area=dict(self.inputs.validated_pickup_area),
            camera_path=CAMERA_PATH,
            camera_resolution=tuple(CAMERA_RESOLUTION),
            camera_frequency_hz=CAMERA_FREQUENCY_HZ,
            camera_focal_length_mm=CAMERA_FOCAL_LENGTH_MM,
            camera_warmup_frames=CAMERA_WARMUP_FRAMES,
            observation_policy=observation_policy,
            safety_policy=safety_policy,
            collision_policy=collision_policy,
            link_collision_policy=link_policy,
            dynamic_policy=dynamic_policy,
            supervisor_policy=supervisor_policy,
            task_sequence=sequence,
        ))
        return ControllerServices(
            task_sequence=sequence,
            scene=scene,
            grasp_monitor=grasp_monitor,
            ik_planner=ik_planner,
            camera_manager=camera_manager,
            perception_factory=perception_factory,
            recovery_coordinator=recovery,
            observation_policy=observation_policy,
            supervisor_policy=supervisor_policy,
            safety_policy=safety_policy,
            collision_preflight_policy=collision_policy,
            dynamic_limit_policy=dynamic_policy,
            link_collision_policy=link_policy,
            plan_composer=plan_composer,
            link_collision_context=link_context,
            task_verifier=verifier,
            result_reporter=reporter,
        )


def gripper_command(config: PickPlaceConfig, opening_m: float) -> GripperPositionCommand:
    """Create a gripper command with validated drive gains.

    Args:
        config: Authoritative pick-and-place configuration.
        opening_m: Requested symmetric finger opening in metres.

    Returns:
        Gripper position command carrying target, stiffness, damping, and force.
    """
    gripper = config.shared.gripper
    return GripperPositionCommand(
        opening_m=opening_m,
        stiffness=gripper.stiffness,
        damping=gripper.damping,
        maximum_force=gripper.maximum_force,
    )
