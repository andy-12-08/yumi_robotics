"""Isaac-aware collision and dynamic preflight for a selected YuMi arm."""

from typing import Any, Callable

from pydantic import BaseModel, ConfigDict
from pxr import Gf, Usd, UsdGeom

from pick_place.core.link_collision import (
    LinkGeometrySample,
    LinkSphere,
    validate_link_trajectory,
)
from pick_place.core.planning import SphericalObstacle, TcpTrajectorySample, validate_tcp_trajectory
from pick_place.core.dynamics import validate_joint_dynamics
from pick_place.core.task_sequence import minimum_jerk
from pick_place.kinematics import deg_to_rad, lerp_pose


class LinkCollisionContext(BaseModel):
    """Bundle reusable kinematics and geometry dependencies for link checks."""

    model_config = ConfigDict(frozen=True, extra="forbid", arbitrary_types_allowed=True)

    solver: Any
    frame_names: tuple[str, ...]
    frame_radii_m: tuple[float, ...]
    policy: Any
    world_translation: Callable[[Any, str], Any]
    parked_paths: tuple[str, ...]
    parked_radii_m: tuple[float, ...]
    body_spheres: tuple[Any, ...]


def validate_tcp_joint_plan(poses, solver, ik_frame, policy):
    """Check TCP clearance along interpolated joint-space plan segments.

    Args:
        poses: Iterable of ``(name, start_pose, end_pose)`` segments in degrees.
        solver: Kinematics solver providing forward kinematics.
        ik_frame: Solver frame representing the controlled end effector.
        policy: TCP sampling and clearance policy.

    Returns:
        Trajectory validation report from the simulator-independent validator.
    """
    samples = []
    count = policy.samples_per_segment
    for segment_name, start_pose, end_pose in poses:
        for index in range(count):
            fraction = index / float(max(1, count - 1))
            joint_pose = lerp_pose(start_pose, end_pose, minimum_jerk(fraction))
            position, _ = solver.compute_forward_kinematics(ik_frame, deg_to_rad(joint_pose))
            samples.append(TcpTrajectorySample(
                segment=segment_name,
                fraction=fraction,
                position_m=tuple(float(value) for value in position),
            ))
    return validate_tcp_trajectory(samples, policy)


def validate_sequence_dynamics(sequence, poses, policy):
    """Check velocity, acceleration, and jerk across a full task sequence.

    Args:
        sequence: Command sequence used during execution.
        poses: Recovery, approach, pick, lift, place-above, and place poses.
        policy: Per-joint dynamic limits and control period.

    Returns:
        Dynamic-limit report for the generated joint samples.
    """
    recovery, approach, pick, lift, place_above, place = poses
    positions = []
    for frame in range(sequence.config.total_frames):
        output = sequence.output(frame, recovery, approach, pick, lift, place_above, place)
        positions.append(tuple(output.arm_pose_deg))
    return validate_joint_dynamics(positions, policy)


def build_static_obstacles(stage: Any, context: LinkCollisionContext):
    """Construct spherical collision obstacles from the live USD scene.

    Args:
        stage: Active USD stage containing the YuMi articulation.
        context: Paths, radii, body geometry, and world-transform dependency.

    Returns:
        Immutable tuple of parked-arm and robot-body spherical obstacles.

    Raises:
        RuntimeError: If a required parked-arm link or robot body prim is absent.
    """
    obstacles = []
    for path, radius in zip(context.parked_paths, context.parked_radii_m):
        position = context.world_translation(stage, path)
        if position is None:
            raise RuntimeError(f"Missing parked-arm collision link: {path}")
        obstacles.append(SphericalObstacle(
            name=f"parked_arm:{path}",
            center_m=tuple(float(value) for value in position),
            radius_m=radius,
        ))
    body_prim = stage.GetPrimAtPath("/yumi/yumi_body")
    if not body_prim:
        raise RuntimeError("Missing robot body collision link: /yumi/yumi_body")
    matrix = UsdGeom.Xformable(body_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    for index, (local_center, radius) in enumerate(context.body_spheres):
        center = matrix.Transform(Gf.Vec3d(*local_center))
        obstacles.append(SphericalObstacle(
            name=f"robot_body:sphere_{index:02d}",
            center_m=tuple(float(value) for value in center),
            radius_m=radius,
        ))
    return tuple(obstacles)


def validate_link_samples(
    segment_name: str, joint_poses, stage: Any, context: LinkCollisionContext,
):
    """Validate swept active-arm geometry for one trajectory segment.

    Args:
        segment_name: Human-readable trajectory segment identifier.
        joint_poses: Ordered active-arm joint samples in degrees.
        stage: Active USD stage used to locate static robot obstacles.
        context: Solver, link geometry, obstacle paths, and collision policy.

    Returns:
        First collision failure or successful minimum-clearance report.
    """
    samples = []
    count = len(joint_poses)
    solver = context.solver.solver() if hasattr(context.solver, "solver") else context.solver
    for index, joint_pose in enumerate(joint_poses):
        links, centers = [], []
        for frame_name, radius in zip(context.frame_names, context.frame_radii_m):
            position, _ = solver.compute_forward_kinematics(
                frame_name, deg_to_rad(joint_pose)
            )
            center = tuple(float(value) for value in position)
            centers.append((frame_name, center, radius))
            links.append(LinkSphere(link_name=frame_name, center_m=center, radius_m=radius))
        for span_index, (start, end) in enumerate(zip(centers, centers[1:])):
            for fraction in (1.0 / 3.0, 2.0 / 3.0):
                center = tuple(
                    start[1][axis] + (end[1][axis] - start[1][axis]) * fraction
                    for axis in range(3)
                )
                links.append(LinkSphere(
                    link_name=f"{start[0]}_to_{end[0]}_span_{span_index}_{fraction:.2f}",
                    center_m=center,
                    radius_m=min(start[2], end[2]),
                    participates_in_self_collision=False,
                ))
        samples.append(LinkGeometrySample(
            segment=segment_name,
            fraction=index / float(max(1, count - 1)),
            links=tuple(links),
        ))
    obstacles = build_static_obstacles(stage, context)
    policy = context.policy.model_copy(update={"obstacles": obstacles})
    return validate_link_trajectory(samples, policy)


def validate_link_joint_plan(poses, sample_validator):
    """Interpolate and collision-check each segment of a joint-space plan.

    Args:
        poses: Iterable of ``(name, start_pose, end_pose)`` segments.
        sample_validator: Callable that validates sampled poses for one segment.

    Returns:
        First rejected segment report, or the final successful report.
    """
    reports = []
    for segment_name, start_pose, end_pose in poses:
        joint_poses = [
            lerp_pose(start_pose, end_pose, minimum_jerk(index / 11.0))
            for index in range(12)
        ]
        report = sample_validator(segment_name, joint_poses)
        reports.append(report)
        if not report.allowed:
            return report
    return reports[-1]
