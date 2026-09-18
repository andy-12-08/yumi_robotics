"""Reusable perception recovery coordination for failed robot attempts."""

from collections.abc import Callable
from typing import Any, Sequence

from pydantic import BaseModel, ConfigDict, Field

from pick_place.isaac.camera import RgbdCameraManager
from pick_place.isaac.perception import PerceptionFactory


class RecoveryConfig(BaseModel):
    """Immutable frame limits for recovery perception."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    warmup_frames: int = Field(gt=0)
    maximum_startup_frames: int = Field(gt=0)


class RecoveryCoordinator:
    """Retarget RGB-D perception and wait for a fresh recovery observation."""

    def __init__(
        self,
        config: RecoveryConfig,
        camera_manager: RgbdCameraManager,
        perception_factory: PerceptionFactory,
    ) -> None:
        """Initialize recovery services.

        Args:
            config: Recovery frame limits.
            camera_manager: Shared camera lifecycle manager.
            perception_factory: RGB-D pipeline factory.
        """
        self.config = config
        self.camera_manager = camera_manager
        self.perception_factory = perception_factory
        self.active = False
        self.frame = 0

    def begin(
        self,
        camera: Any,
        perception: Any,
        recovery_xy_m: Sequence[float],
        camera_pose: Callable[[Sequence[float]], tuple[Sequence[float], Sequence[float]]],
    ) -> None:
        """Aim the camera and clear stale detections.

        Args:
            camera: Initialized Isaac camera.
            perception: Active calibrated perception pipeline.
            recovery_xy_m: Expected cube XY in metres.
            camera_pose: Function mapping cube XY to camera pose.
        """
        position, look_at = camera_pose(recovery_xy_m)
        self.camera_manager.aim(camera, position, look_at)
        self.perception_factory.retarget(
            perception, (float(recovery_xy_m[0]), float(recovery_xy_m[1]))
        )
        self.frame = 0
        self.active = True

    def poll(self, plan: Callable[[], None]) -> bool:
        """Advance recovery and run planning when fresh frames are available.

        Args:
            plan: Callback that observes and replans the task.

        Returns:
            ``True`` when recovery planning completes.
        """
        if not self.active:
            return False
        self.frame += 1
        if self.frame < self.config.warmup_frames:
            return False
        try:
            plan()
        except LookupError:
            if self.frame < self.config.maximum_startup_frames:
                return False
            raise
        self.active = False
        return True

    def reset(self) -> None:
        """Reset recovery state for a new production cycle."""
        self.active = False
        self.frame = 0
