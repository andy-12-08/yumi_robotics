"""Reusable RGB-D camera lifecycle management for Isaac Sim."""

from typing import Any, Sequence
from uuid import uuid4

import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from pxr import Gf, Usd

from isaacsim.core.utils.rotations import lookat_to_quatf
from isaacsim.sensors.camera import Camera

from pick_place.runtime_state import RuntimeState
from pick_place.isaac.render_freshness import rendering_sequence


class CameraConfig(BaseModel):
    """Immutable settings for one reusable Isaac RGB-D camera."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    arm_name: str = Field(min_length=1)
    prim_path: str = Field(pattern=r"^/")
    resolution: tuple[int, int]
    frequency_hz: float = Field(gt=0.0)
    focal_length_mm: float = Field(gt=0.0)
    up_axis: tuple[float, float, float]
    orientation_wxyz: tuple[float, float, float, float] | None = None
    near_clip_m: float = Field(gt=0.0)
    far_clip_m: float = Field(gt=0.0)


class RgbdCameraManager:
    """Create, cache, reposition, and resume an Isaac RGB-D camera."""

    def __init__(self, config: CameraConfig, runtime: RuntimeState) -> None:
        """Initialize the manager.

        Args:
            config: Validated camera settings.
            runtime: Process-local camera cache.
        """
        self.config = config
        self.runtime = runtime
        self.position: tuple[float, float, float] | None = None
        self.look_at: tuple[float, float, float] | None = None
        self.prim_path: str | None = None

    @staticmethod
    def _render_frame_index(camera: Any) -> Any:
        """Return Isaac's latest comparable render sequence when available."""
        try:
            frame = camera.get_current_frame()
        except Exception:
            return None
        return rendering_sequence(frame)

    def _orientation(self, position: Sequence[float], look_at: Sequence[float]) -> np.ndarray:
        """Compute a stable USD-camera orientation in WXYZ quaternion order.

        Args:
            position: World XYZ camera position in metres.
            look_at: World XYZ point that the camera's negative Z axis should face.

        Returns:
            Configured fixed orientation, or a generated look-at quaternion.

        Notes:
            When the configured up axis is parallel to the viewing direction,
            the least-aligned Cartesian axis is selected to avoid degeneracy.
        """
        if self.config.orientation_wxyz is not None:
            return np.asarray(self.config.orientation_wxyz, dtype=float)
        # ``lookat_to_quatf`` builds a +Z-forward basis. Passing target first
        # intentionally makes USD camera -Z point at the target. Its up vector
        # must not be parallel to that viewing axis or Gf normalizes a zero
        # cross-product and returns an arbitrary sideways orientation.
        position_vector = np.asarray(position, dtype=float)
        look_at_vector = np.asarray(look_at, dtype=float)
        backward = position_vector - look_at_vector
        up_axis = np.asarray(self.config.up_axis, dtype=float)
        if np.linalg.norm(np.cross(up_axis, backward)) < 1e-8:
            candidates = np.eye(3, dtype=float)
            direction = backward / max(float(np.linalg.norm(backward)), 1e-12)
            up_axis = min(candidates, key=lambda axis: abs(float(np.dot(axis, direction))))
        quaternion = lookat_to_quatf(
            Gf.Vec3f(*look_at), Gf.Vec3f(*position), Gf.Vec3f(*up_axis)
        )
        imaginary = quaternion.GetImaginary()
        return np.asarray(
            [quaternion.GetReal(), imaginary[0], imaginary[1], imaginary[2]],
            dtype=float,
        )

    def aim(self, camera: Any, position: Sequence[float], look_at: Sequence[float]) -> None:
        """Move and resume an initialized camera.

        Args:
            camera: Isaac camera instance.
            position: World XYZ camera position in metres.
            look_at: World XYZ target in metres.
        """
        previous_render_frame = self._render_frame_index(camera)
        position = tuple(float(value) for value in position)
        look_at = tuple(float(value) for value in look_at)
        camera.set_world_pose(
            position=np.asarray(position, dtype=float),
            orientation=self._orientation(position, look_at),
            camera_axes="usd",
        )
        camera.set_focal_length(self.config.focal_length_mm)
        camera.set_clipping_range(
            near_distance=self.config.near_clip_m,
            far_distance=self.config.far_clip_m,
        )
        if hasattr(camera, "resume"):
            camera.resume()
        camera._yumi_camera_generation = (
            int(getattr(camera, "_yumi_camera_generation", 0)) + 1
        )
        camera._yumi_minimum_render_frame = previous_render_frame
        self.position, self.look_at = position, look_at
        self.runtime.shared_camera_pose = (position, look_at)

    def acquire(
        self,
        stage: Usd.Stage,
        position: Sequence[float],
        look_at: Sequence[float],
    ) -> Any:
        """Return an initialized camera at the requested pose.

        Args:
            stage: Active USD stage.
            position: World XYZ camera position in metres.
            look_at: World XYZ target in metres.

        Returns:
            Initialized Isaac camera instance.
        """
        key = (self.config.arm_name, self.config.prim_path, self.config.resolution)
        camera = self.runtime.shared_camera
        reusable = (
            camera is not None
            and self.runtime.shared_camera_key == key
            and self.runtime.shared_camera_stage is stage
        )
        if reusable:
            try:
                cached_prim_path = getattr(camera, "prim_path", None)
                if cached_prim_path and stage.GetPrimAtPath(cached_prim_path).IsValid():
                    self.aim(camera, position, look_at)
                    self.prim_path = cached_prim_path
                    return camera
            except Exception:
                reusable = False
        if camera is not None:
            try:
                camera.destroy()
            finally:
                self.runtime.shared_camera = None
                self.runtime.shared_camera_key = None
                self.runtime.shared_camera_stage = None
                self.runtime.shared_camera_pose = None

        # Camera.destroy() tears down Replicator resources but intentionally
        # leaves the USD camera prim behind. Reusing that same prim/render-
        # product identity can keep publishing the preceding camera's pixels
        # even though projection APIs read the new pose. Remove only our
        # retired camera prims and give every new sensor a fresh identity.
        base_path = self.config.prim_path
        stale_paths = [
            str(prim.GetPath())
            for prim in stage.Traverse()
            if prim.GetTypeName() == "Camera"
            and (
                str(prim.GetPath()) == base_path
                or str(prim.GetPath()).startswith(f"{base_path}_")
            )
        ]
        for stale_path in stale_paths:
            stage.RemovePrim(stale_path)
        camera_prim_path = f"{base_path}_{uuid4().hex[:12]}"
        camera = Camera(
            prim_path=camera_prim_path,
            position=np.asarray(position, dtype=float),
            orientation=self._orientation(position, look_at),
            resolution=self.config.resolution,
            frequency=self.config.frequency_hz,
        )
        self.aim(camera, position, look_at)
        camera.initialize()
        camera.add_distance_to_image_plane_to_frame()
        self.runtime.shared_camera = camera
        self.runtime.shared_camera_key = key
        self.runtime.shared_camera_stage = stage
        self.runtime.shared_camera_pose = (self.position, self.look_at)
        self.prim_path = camera_prim_path
        return camera
