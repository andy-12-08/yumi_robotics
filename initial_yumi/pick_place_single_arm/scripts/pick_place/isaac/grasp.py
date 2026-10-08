"""Reusable USD grasp geometry and placement verification."""

from typing import Any, Sequence

from pydantic import BaseModel, ConfigDict, Field
from pxr import Gf, Sdf, Usd, UsdGeom


class GraspGeometry(BaseModel):
    """Immutable finger geometry used to evaluate a physical grasp."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    cube_prim_path: str = Field(pattern=r"^/")
    finger_prim_paths: tuple[str, str]
    local_x_mid_m: float
    local_y_mid_m: float
    local_tip_z_m: float
    local_body_z_m: float


class GraspMonitor:
    """Measure cube alignment relative to physical gripper fingers."""

    def __init__(self, geometry: GraspGeometry) -> None:
        """Initialize physical grasp measurements from immutable geometry.

        Args:
            geometry: Validated cube and finger geometry.
        """
        self.geometry = geometry

    @staticmethod
    def world_translation(stage: Usd.Stage, path: str) -> Any | None:
        """Read a USD prim's world translation.

        Args:
            stage: Active USD stage.
            path: Absolute path of the requested prim.

        Returns:
            World-frame translation, or ``None`` when the prim is absent.
        """
        prim = stage.GetPrimAtPath(Sdf.Path(path))
        if not prim:
            return None
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        ).ExtractTranslation()

    def _finger_points(self, stage: Usd.Stage, local_z_m: float) -> list[Any] | None:
        """Transform matching local finger reference points into world space.

        Args:
            stage: Active USD stage containing both finger prims.
            local_z_m: Finger-local axial coordinate in metres.

        Returns:
            Two world-frame points, or ``None`` if either finger is absent.
        """
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        local = Gf.Vec3d(
            self.geometry.local_x_mid_m,
            self.geometry.local_y_mid_m,
            local_z_m,
        )
        points = []
        for path in self.geometry.finger_prim_paths:
            prim = stage.GetPrimAtPath(Sdf.Path(path))
            if not prim:
                return None
            points.append(cache.GetLocalToWorldTransform(prim).Transform(local))
        return points

    def finger_reference(self, stage: Usd.Stage) -> tuple[Any, Any] | None:
        """Calculate the finger-tip midpoint and outward gripper axis.

        Args:
            stage: Active USD stage containing both fingers.

        Returns:
            Midpoint and normalized outward axis, or ``None`` if unavailable.
        """
        tips = self._finger_points(stage, self.geometry.local_tip_z_m)
        bodies = self._finger_points(stage, self.geometry.local_body_z_m)
        if tips is None or bodies is None:
            return None
        tip_midpoint = (tips[0] + tips[1]) * 0.5
        body_midpoint = (bodies[0] + bodies[1]) * 0.5
        return tip_midpoint, (tip_midpoint - body_midpoint).GetNormalized()

    def cube_to_pad_distance_m(self, stage: Usd.Stage) -> float | None:
        """Measure cube-centre distance from the finger-tip midpoint.

        Args:
            stage: Active USD stage containing cube and finger prims.

        Returns:
            Three-dimensional separation in metres, or ``None`` if unavailable.
        """
        cube = self.world_translation(stage, self.geometry.cube_prim_path)
        reference = self.finger_reference(stage)
        if cube is None or reference is None:
            return None
        return float((cube - reference[0]).GetLength())

    def metrics(self, stage: Usd.Stage) -> dict[str, Any]:
        """Measure cube centering relative to both finger tips.

        Args:
            stage: Active USD stage containing cube and finger prims.

        Returns:
            Cube-to-pad distance, finger imbalance, and individual distances.
        """
        cube = self.world_translation(stage, self.geometry.cube_prim_path)
        tips = self._finger_points(stage, self.geometry.local_tip_z_m)
        pad_distance = self.cube_to_pad_distance_m(stage)
        if cube is None or tips is None:
            return {
                "cube_to_pad_m": pad_distance,
                "finger_imbalance_m": None,
                "finger_distances_m": None,
            }
        distances = [float((cube - tip).GetLength()) for tip in tips]
        return {
            "cube_to_pad_m": pad_distance,
            "finger_imbalance_m": abs(distances[0] - distances[1]),
            "finger_distances_m": distances,
        }

    def placement_error_m(
        self,
        stage: Usd.Stage,
        target_xy_m: Sequence[float],
    ) -> float | None:
        """Return planar cube error from a target in metres.

        Args:
            stage: Active USD stage.
            target_xy_m: Target XY position in metres.

        Returns:
            Euclidean XY error, or ``None`` if the cube is missing.
        """
        cube = self.world_translation(stage, self.geometry.cube_prim_path)
        if cube is None:
            return None
        dx = float(cube[0]) - float(target_xy_m[0])
        dy = float(cube[1]) - float(target_xy_m[1])
        return float((dx * dx + dy * dy) ** 0.5)
