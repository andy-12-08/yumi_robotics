"""Trajectory composition shared by both production arms."""

import math

from pick_place.core.task_sequence import minimum_jerk


def sample_trajectory_rows(rows, alpha):
    """Interpolate a joint waypoint sequence at normalized path progress.

    Args:
        rows: Ordered joint-position waypoints in degrees.
        alpha: Normalized progress; values outside ``[0, 1]`` are clamped.

    Returns:
        Interpolated joint-position row as a list of floats.
    """
    alpha = min(max(float(alpha), 0.0), 1.0)
    scaled = alpha * (len(rows) - 1)
    lower = int(math.floor(scaled))
    upper = min(lower + 1, len(rows) - 1)
    blend = scaled - lower
    return [
        float(a) + (float(b) - float(a)) * blend
        for a, b in zip(rows[lower], rows[upper])
    ]


class CumotionPickPlaceSequence:
    """Combine cuMotion free-space paths with constrained contact phases."""

    def __init__(self, constrained_sequence):
        """Create a sequence that can substitute planned free-space paths.

        Args:
            constrained_sequence: Deterministic contact-phase sequence whose
                configuration and fallback outputs remain authoritative.
        """
        self.constrained_sequence = constrained_sequence
        self.config = constrained_sequence.config
        self.free_space = {}

    def boundary_frames(self):
        """Return absolute phase boundaries from the constrained sequence."""
        return self.constrained_sequence.boundary_frames()

    def set_path(self, phase, samples_deg):
        """Assign sampled joint poses to a free-space phase."""
        self.free_space[phase] = [list(row) for row in samples_deg]

    def output(
        self, frame, recovery_pose, approach_pose, pick_pose, lift_pose,
        place_above_pose, place_pose, on_lift_start=lambda: None,
    ):
        """Produce one task command, substituting planned free-space paths.

        Args:
            frame: Zero-based execution frame.
            recovery_pose: Joint pose at the start of approach.
            approach_pose: Joint pose above the pickup object.
            pick_pose: Joint pose at grasp height.
            lift_pose: Joint pose after lifting the object.
            place_above_pose: Joint pose above the placement target.
            place_pose: Joint pose at release height.
            on_lift_start: Callback invoked when the lift phase executes.

        Returns:
            Sequence output containing the phase, arm pose, and gripper target.
        """
        output = self.constrained_sequence.output(
            frame, recovery_pose, approach_pose, pick_pose, lift_pose,
            place_above_pose, place_pose, on_lift_start,
        )
        lengths = self.config.phase_lengths
        starts = []
        total = 0
        for length in lengths:
            starts.append(total)
            total += length
        phase_starts = {
            "approach_above_cube": starts[0],
            "transport": starts[5],
            "final_settle": starts[10],
        }
        if output.phase in self.free_space and output.phase in phase_starts:
            index = (0, 5, 10)[("approach_above_cube", "transport", "final_settle").index(output.phase)]
            alpha = minimum_jerk(
                (frame - phase_starts[output.phase]) / float(max(1, lengths[index] - 1))
            )
            output.arm_pose_deg = tuple(
                sample_trajectory_rows(self.free_space[output.phase], alpha)
            )
        return output
