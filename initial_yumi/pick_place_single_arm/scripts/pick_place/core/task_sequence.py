"""Deterministic task-level sequencing, independent of Isaac Sim.

This module deliberately contains no USD, PhysX, or Isaac imports.  It can be
unit-tested on the host and later reused by another simulator or robot adapter.
"""

from typing import Callable, Sequence, Tuple

from pydantic import BaseModel

from .interpolation import interpolate_values


Pose = Sequence[float]


class SequenceConfig(BaseModel):
    """Define frame counts and drive commands for each task phase."""
    approach_frames: int
    descend_frames: int
    settle_open_frames: int
    close_frames: int
    lift_frames: int
    transport_frames: int
    lower_frames: int
    place_hold_frames: int
    release_frames: int
    retreat_frames: int
    final_settle_frames: int
    gripper_open: float
    gripper_closed: float
    gripper_place_release: float
    control_period_s: float = 1.0 / 60.0

    class Config:
        """Represent Config."""
        extra = "forbid"

    @property
    def phase_lengths(self) -> Tuple[int, ...]:
        """Return phase frame counts in the order used by sequence execution.

        Returns:
            Eleven frame counts from approach through final settling. The
            ordering is the contract consumed by boundary and output logic.
        """
        return (
            self.approach_frames,
            self.descend_frames,
            self.settle_open_frames,
            self.close_frames,
            self.lift_frames,
            self.transport_frames,
            self.lower_frames,
            self.place_hold_frames,
            self.release_frames,
            self.retreat_frames,
            self.final_settle_frames,
        )

    @property
    def total_frames(self) -> int:
        """Return the complete attempt duration measured in control frames."""
        return sum(self.phase_lengths)

    @property
    def phase_durations_s(self) -> Tuple[float, ...]:
        """Return each execution-phase duration in seconds."""
        return tuple(length * self.control_period_s for length in self.phase_lengths)


class SequenceOutput(BaseModel):
    """Store the phase and set-points produced for one task frame."""
    phase: str
    arm_pose_deg: Tuple[float, ...]
    gripper_target_m: float

    class Config:
        """Represent Config."""
        extra = "forbid"


def minimum_jerk(value: float) -> float:
    """Quintic timing law with zero endpoint velocity and acceleration."""
    value = min(max(float(value), 0.0), 1.0)
    return 10.0 * value**3 - 15.0 * value**4 + 6.0 * value**5


def _progress(frame: int, start: int, length: int) -> float:
    """Compute clamped minimum-jerk progress through a frame interval.

    Args:
        frame: Current absolute attempt frame.
        start: Absolute frame at which the phase begins.
        length: Number of frames allocated to the phase.

    Returns:
        Smooth normalized progress in the inclusive range ``[0, 1]``.
    """
    return minimum_jerk((frame - start) / float(max(1, length - 1)))


class PickPlaceSequence:
    """Produces task phase and set-points for one pick/place attempt."""

    def __init__(self, config: SequenceConfig):
        """Create a deterministic sequence from validated phase settings.

        Args:
            config: Phase durations and arm/gripper command values.
        """
        self.config = config

    def boundary_frames(self):
        """Compute frames at which a phase begins or its predecessor ends.

        Returns:
            Set containing frame zero and the final frame of every phase
            except the terminal settling phase.
        """
        total = 0
        boundaries = {0}
        for length in self.config.phase_lengths[:-1]:
            total += length
            boundaries.add(total - 1)
        return boundaries

    def output(
        self,
        frame: int,
        recovery_pose: Pose,
        approach_pose: Pose,
        pick_pose: Pose,
        lift_pose: Pose,
        place_above_pose: Pose,
        place_pose: Pose,
        on_lift_start: Callable[[], None] = lambda: None,
    ) -> SequenceOutput:
        """Compute the arm and gripper command for one attempt frame.

        Args:
            frame: Zero-based frame within the current attempt.
            recovery_pose: Joint pose from which approach begins, in degrees.
            approach_pose: Joint pose above the cube, in degrees.
            pick_pose: Joint pose at grasp height, in degrees.
            lift_pose: Joint pose after lifting the cube, in degrees.
            place_above_pose: Joint pose above the placement target, in degrees.
            place_pose: Joint pose at release height, in degrees.
            on_lift_start: Callback invoked while executing the lift phase.

        Returns:
            Phase name and corresponding arm/gripper set-points.
        """
        c = self.config
        lengths = c.phase_lengths
        starts = []
        total = 0
        for length in lengths:
            starts.append(total)
            total += length

        if frame < starts[1]:
            pose = interpolate_values(recovery_pose, approach_pose, _progress(frame, starts[0], lengths[0]))
            return SequenceOutput(phase="approach_above_cube", arm_pose_deg=pose, gripper_target_m=c.gripper_open)
        if frame < starts[2]:
            pose = interpolate_values(approach_pose, pick_pose, _progress(frame, starts[1], lengths[1]))
            return SequenceOutput(phase="descend_to_cube", arm_pose_deg=pose, gripper_target_m=c.gripper_open)
        if frame < starts[3]:
            return SequenceOutput(phase="settle_open", arm_pose_deg=tuple(pick_pose), gripper_target_m=c.gripper_open)
        if frame < starts[4]:
            alpha = _progress(frame, starts[3], lengths[3])
            grip = c.gripper_open + (c.gripper_closed - c.gripper_open) * alpha
            return SequenceOutput(phase="close_gripper", arm_pose_deg=tuple(pick_pose), gripper_target_m=grip)
        if frame < starts[5]:
            on_lift_start()
            pose = interpolate_values(pick_pose, lift_pose, _progress(frame, starts[4], lengths[4]))
            return SequenceOutput(phase="lift", arm_pose_deg=pose, gripper_target_m=c.gripper_closed)
        if frame < starts[6]:
            pose = interpolate_values(lift_pose, place_above_pose, _progress(frame, starts[5], lengths[5]))
            return SequenceOutput(phase="transport", arm_pose_deg=pose, gripper_target_m=c.gripper_closed)
        if frame < starts[7]:
            pose = interpolate_values(place_above_pose, place_pose, _progress(frame, starts[6], lengths[6]))
            return SequenceOutput(phase="lower_to_place", arm_pose_deg=pose, gripper_target_m=c.gripper_closed)
        if frame < starts[8]:
            return SequenceOutput(phase="place_hold", arm_pose_deg=tuple(place_pose), gripper_target_m=c.gripper_closed)
        if frame < starts[9]:
            alpha = _progress(frame, starts[8], lengths[8])
            grip = c.gripper_closed + (c.gripper_place_release - c.gripper_closed) * alpha
            return SequenceOutput(phase="release_open", arm_pose_deg=tuple(place_pose), gripper_target_m=grip)
        if frame < starts[10]:
            alpha = _progress(frame, starts[9], lengths[9])
            if alpha < 0.45:
                grip = c.gripper_place_release
            else:
                open_alpha = minimum_jerk((alpha - 0.45) / 0.55)
                grip = c.gripper_place_release + (c.gripper_open - c.gripper_place_release) * open_alpha
            pose = interpolate_values(place_pose, place_above_pose, alpha)
            return SequenceOutput(phase="retreat", arm_pose_deg=pose, gripper_target_m=grip)
        return SequenceOutput(phase="final_settle", arm_pose_deg=tuple(place_above_pose), gripper_target_m=c.gripper_open)
