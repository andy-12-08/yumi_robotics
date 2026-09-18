"""Reusable USD scene construction and robot-pose services."""

from typing import Any, Sequence

from pydantic import BaseModel, ConfigDict, Field
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from pick_place.core.calibration import RigidTransform
from pick_place.isaac.usd import set_attribute


def _set_xform_operation(
    prim: Any,
    value: Sequence[float],
    operation_type: Any,
) -> None:
    """Set or create a supported three-component USD transform operation.

    Args:
        prim: USD prim whose ordered transform operations are modified.
        value: Three-component transform value.
        operation_type: USD translate or scale operation type.

    Raises:
        ValueError: If the requested operation is neither translate nor scale.
    """
    xform = UsdGeom.Xformable(prim)
    for operation in xform.GetOrderedXformOps():
        if operation.GetOpType() == operation_type:
            operation.Set(Gf.Vec3d(*value))
            return
    if operation_type == UsdGeom.XformOp.TypeTranslate:
        xform.AddTranslateOp().Set(Gf.Vec3d(*value))
        return
    if operation_type == UsdGeom.XformOp.TypeScale:
        xform.AddScaleOp().Set(Gf.Vec3d(*value))
        return
    raise ValueError(f"Unsupported transform operation: {operation_type}")


def set_translate(prim: Any, value: Sequence[float]) -> None:
    """Set a prim translation in metres.

    Args:
        prim: Target USD prim.
        value: XYZ translation in metres.
    """
    _set_xform_operation(prim, value, UsdGeom.XformOp.TypeTranslate)


def set_scale(prim: Any, value: Sequence[float]) -> None:
    """Set a prim scale.

    Args:
        prim: Target USD prim.
        value: XYZ scale factors.
    """
    _set_xform_operation(prim, value, UsdGeom.XformOp.TypeScale)


def bind_physics_material(prim: Any, material: Any) -> None:
    """Bind a USD material for physics contacts.

    Args:
        prim: Target USD prim.
        material: USD physics material.
    """
    binding = UsdShade.MaterialBindingAPI.Apply(prim)
    try:
        binding.Bind(material, materialPurpose="physics")
    except TypeError:
        binding.Bind(material)


def set_arm_pose(
    stage: Usd.Stage,
    joint_paths: Sequence[str],
    pose_deg: Sequence[float],
    update_state: bool = False,
) -> None:
    """Command joint drives and optionally synchronize joint state.

    Args:
        stage: Active USD stage.
        joint_paths: Revolute-joint prim paths.
        pose_deg: Joint targets in degrees.
        update_state: Whether to write joint state immediately.
    """
    for path, value in zip(joint_paths, pose_deg):
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        set_attribute(prim, "drive:angular:physics:targetPosition", float(value), Sdf.ValueTypeNames.Float)
        set_attribute(prim, "drive:angular:physics:targetVelocity", 0.0, Sdf.ValueTypeNames.Float)
        set_attribute(prim, "drive:angular:physics:stiffness", 9000.0, Sdf.ValueTypeNames.Float)
        set_attribute(prim, "drive:angular:physics:damping", 900.0, Sdf.ValueTypeNames.Float)
        set_attribute(prim, "drive:angular:physics:maxForce", 10000.0, Sdf.ValueTypeNames.Float)
        if update_state:
            set_attribute(prim, "state:angular:physics:position", float(value), Sdf.ValueTypeNames.Float)
            set_attribute(prim, "state:angular:physics:velocity", 0.0, Sdf.ValueTypeNames.Float)


class SceneConfig(BaseModel):
    """Immutable paths and physical properties for a pick/place scene."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    robot_root_path: str = Field(pattern=r"^/")
    cube_path: str = Field(pattern=r"^/")
    cube_material_path: str = Field(pattern=r"^/")
    cube_visual_material_path: str = Field(pattern=r"^/")
    ground_path: str = Field(pattern=r"^/")
    finger_collider_paths: tuple[str, str]
    cube_size_m: float = Field(gt=0.0)
    cube_mass_kg: float = Field(gt=0.0)
    cube_color_rgb: tuple[float, float, float]
    static_friction: float = Field(ge=0.0)
    dynamic_friction: float = Field(ge=0.0)
    contact_offset_m: float = Field(ge=0.0)


class PickPlaceScene:
    """Build and query the USD entities used by pick/place tasks."""

    def __init__(self, config: SceneConfig) -> None:
        """Initialize scene construction from immutable physical settings.

        Args:
            config: Validated scene configuration.
        """
        self.config = config

    def world_to_robot_transform(self, stage: Usd.Stage) -> RigidTransform:
        """Measure the live world-to-robot transform.

        Args:
            stage: Active USD stage.

        Returns:
            Rigid world-to-robot transform.
        """
        prim = stage.GetPrimAtPath(self.config.robot_root_path)
        if not prim:
            raise RuntimeError(f"Cannot calibrate frames: missing {self.config.robot_root_path}")
        transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        ).GetInverse()
        translation = transform.ExtractTranslation()
        quaternion = transform.ExtractRotation().GetQuat()
        imaginary = quaternion.GetImaginary()
        return RigidTransform(
            source_frame="world",
            target_frame="yumi_base",
            translation_m=tuple(float(translation[i]) for i in range(3)),
            rotation_xyzw=tuple(float(imaginary[i]) for i in range(3)) + (float(quaternion.GetReal()),),
        )

    def setup_physics(self, stage: Usd.Stage) -> Any:
        """Configure scene contacts and return the cube material.

        Args:
            stage: Active USD stage.

        Returns:
            Configured USD physics material.
        """
        if not stage.GetPrimAtPath("/physicsScene"):
            UsdPhysics.Scene.Define(stage, "/physicsScene")
        material = UsdShade.Material.Define(stage, self.config.cube_material_path)
        api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        api.CreateStaticFrictionAttr().Set(self.config.static_friction)
        api.CreateDynamicFrictionAttr().Set(self.config.dynamic_friction)
        api.CreateRestitutionAttr().Set(0.0)
        material.GetPrim().CreateAttribute("physxMaterial:frictionCombineMode", Sdf.ValueTypeNames.Token).Set("max")
        material.GetPrim().CreateAttribute("physxMaterial:restitutionCombineMode", Sdf.ValueTypeNames.Token).Set("min")
        ground = stage.GetPrimAtPath(self.config.ground_path)
        if ground:
            UsdPhysics.CollisionAPI.Apply(ground)
        for path in self.config.finger_collider_paths:
            prim = stage.GetPrimAtPath(path)
            if prim:
                set_attribute(prim, "physics:collisionEnabled", True, Sdf.ValueTypeNames.Bool)
                set_attribute(prim, "physics:approximation", "convexHull", Sdf.ValueTypeNames.Token)
                set_attribute(prim, "physxCollision:contactOffset", self.config.contact_offset_m, Sdf.ValueTypeNames.Float)
                set_attribute(prim, "physxCollision:restOffset", 0.0, Sdf.ValueTypeNames.Float)
                bind_physics_material(prim, material)
        return material

    def create_cube(self, stage: Usd.Stage, material: Any, xy_m: Sequence[float], kinematic: bool = False) -> None:
        """Create the dynamic task cube.

        Args:
            stage: Active USD stage.
            material: Contact material returned by ``setup_physics``.
            xy_m: Cube-centre XY position in metres.
            kinematic: Whether to hold the cube kinematic initially.
        """
        existing = stage.GetPrimAtPath(self.config.cube_path)
        cube = (
            UsdGeom.Cube(existing)
            if existing and existing.GetTypeName() == "Cube"
            else UsdGeom.Cube.Define(stage, self.config.cube_path)
        )
        prim = cube.GetPrim()
        cube.CreateSizeAttr(1.0)
        cube.CreateDisplayColorAttr([Gf.Vec3f(*self.config.cube_color_rgb)])
        visual = UsdShade.Material.Define(stage, self.config.cube_visual_material_path)
        shader = UsdShade.Shader.Define(stage, self.config.cube_visual_material_path + "/PreviewSurface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*self.config.cube_color_rgb))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.35)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
        visual.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(visual)
        height = self.config.cube_size_m * 0.5
        set_translate(prim, [float(xy_m[0]), float(xy_m[1]), height])
        set_scale(prim, [self.config.cube_size_m] * 3)
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mass_api = UsdPhysics.MassAPI.Apply(prim)
        inertia = self.config.cube_mass_kg * self.config.cube_size_m**2 / 6.0
        mass_api.CreateMassAttr(self.config.cube_mass_kg)
        mass_api.CreateCenterOfMassAttr().Set(Gf.Vec3f(0.0))
        mass_api.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(inertia))
        set_attribute(prim, "physics:kinematicEnabled", kinematic, Sdf.ValueTypeNames.Bool)
        set_attribute(prim, "physics:velocity", Gf.Vec3f(0.0), Sdf.ValueTypeNames.Vector3f)
        set_attribute(prim, "physics:angularVelocity", Gf.Vec3f(0.0), Sdf.ValueTypeNames.Vector3f)
        set_attribute(prim, "physxCollision:contactOffset", self.config.contact_offset_m, Sdf.ValueTypeNames.Float)
        set_attribute(prim, "physxCollision:restOffset", 0.0, Sdf.ValueTypeNames.Float)
        set_attribute(prim, "physxRigidBody:enableCCD", True, Sdf.ValueTypeNames.Bool)
        set_attribute(prim, "physxRigidBody:solverPositionIterationCount", 96, Sdf.ValueTypeNames.Int)
        set_attribute(prim, "physxRigidBody:solverVelocityIterationCount", 24, Sdf.ValueTypeNames.Int)
        bind_physics_material(prim, material)

    @staticmethod
    def create_square_marker(stage: Usd.Stage, path: str, xy_m: Sequence[float], color_rgb: Sequence[float], half_size_m: float, z_m: float = 0.0005) -> None:
        """Create or update a square task marker.

        Args:
            stage: Active USD stage.
            path: Marker prim path.
            xy_m: Marker centre XY in metres.
            color_rgb: Display colour.
            half_size_m: Marker half-width in metres.
            z_m: Marker height in metres.
        """
        prim = stage.GetPrimAtPath(path)
        marker = UsdGeom.Mesh(prim) if prim else UsdGeom.Mesh.Define(stage, path)
        x, y = float(xy_m[0]), float(xy_m[1])
        marker.CreatePointsAttr([Gf.Vec3f(x-half_size_m,y-half_size_m,z_m),Gf.Vec3f(x+half_size_m,y-half_size_m,z_m),Gf.Vec3f(x+half_size_m,y+half_size_m,z_m),Gf.Vec3f(x-half_size_m,y+half_size_m,z_m)])
        marker.CreateFaceVertexCountsAttr([4])
        marker.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        marker.CreateDisplayColorAttr([Gf.Vec3f(*color_rgb)])

    @staticmethod
    def marker_xy(stage: Usd.Stage, path: str, fallback_xy_m: Sequence[float]) -> list[float]:
        """Return a marker centroid or the supplied fallback.

        Args:
            stage: Active USD stage.
            path: Marker prim path.
            fallback_xy_m: XY returned when the marker is absent.

        Returns:
            Marker-centre XY in metres.
        """
        prim = stage.GetPrimAtPath(path)
        if not prim:
            return list(fallback_xy_m)
        points = UsdGeom.Mesh(prim).GetPointsAttr().Get()
        if points:
            centroid = sum((Gf.Vec3d(point) for point in points), Gf.Vec3d()) / len(points)
            world = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).Transform(centroid)
            return [float(world[0]), float(world[1])]
        world = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        return [float(world[0]), float(world[1])]
