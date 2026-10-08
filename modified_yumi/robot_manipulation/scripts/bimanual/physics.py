"""Contact-physics configuration for the physical one-arm chip grasp."""

from dataclasses import dataclass

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from .geometry import Bounds, bounds_min_max, set_attribute


@dataclass(frozen=True)
class ContactPhysicsSettings:
    """Numerical settings used by the physically simulated chip grasp."""

    mass_kg: float = 0.05
    static_friction: float = 8.0
    dynamic_friction: float = 6.0
    position_iterations: int = 16
    velocity_iterations: int = 4
    linear_damping: float = 0.1
    angular_damping: float = 1.0
    contact_offset_m: float = 0.001
    rest_offset_m: float = 0.0


@dataclass(frozen=True)
class ContactPhysicsState:
    """Runtime objects and fixture evidence produced by physics setup."""

    material_api: UsdPhysics.MaterialAPI
    stationary_support_paths: tuple[str, ...]
    stationary_support_initial_bounds: dict[str, Bounds]
    stationary_support_collisions_enabled: bool


class ContactPhysicsConfigurator:
    """Configure chip, fingertip, fixture, and contact-report properties."""

    def __init__(
        self,
        stage: Usd.Stage,
        object_prim: Usd.Prim,
        robot_root_path: str,
        settings: ContactPhysicsSettings | None = None,
    ) -> None:
        """Store scene objects and immutable contact settings.

        Args:
            stage: Active Isaac USD stage.
            object_prim: Dynamic chip/housing prim.
            robot_root_path: Root path of the YuMi articulation.
            settings: Optional contact-physics tuning values.

        Returns:
            None.
        """
        self.stage = stage
        self.object = object_prim
        self.robot_root_path = robot_root_path.rstrip("/")
        self.settings = settings or ContactPhysicsSettings()

    def configure(self) -> ContactPhysicsState:
        """Apply the complete idempotent physical-contact configuration.

        Returns:
            Material handle and stationary-fixture evidence needed at runtime.
        """
        material, material_api = self._configure_material()
        self._configure_dynamic_object()
        support_paths, support_bounds = self._configure_fixture_supports()
        collision_targets = self._configure_collision_shapes()
        self._configure_gripper_drives()
        self._bind_material(material, collision_targets)
        self._enable_contact_reports(collision_targets)
        return ContactPhysicsState(
            material_api=material_api,
            stationary_support_paths=support_paths,
            stationary_support_initial_bounds=support_bounds,
            stationary_support_collisions_enabled=True,
        )

    def _configure_material(self) -> tuple[UsdShade.Material, UsdPhysics.MaterialAPI]:
        """Create or update the shared high-friction contact material.

        Returns:
            USD material and its physics API handle.
        """
        material = UsdShade.Material.Define(self.stage, "/World/BimanualGripMaterial")
        api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        api.CreateStaticFrictionAttr().Set(self.settings.static_friction)
        api.CreateDynamicFrictionAttr().Set(self.settings.dynamic_friction)
        api.CreateRestitutionAttr().Set(0.0)
        set_attribute(
            material.GetPrim(),
            "physxMaterial:frictionCombineMode",
            "average",
            Sdf.ValueTypeNames.Token,
        )
        return material, api

    def _configure_dynamic_object(self) -> None:
        """Apply realistic mass, damping, CCD, and solver accuracy to the chip.

        Returns:
            None.
        """
        UsdPhysics.MassAPI.Apply(self.object).CreateMassAttr().Set(self.settings.mass_kg)
        values = (
            ("physxRigidBody:enableCCD", True, Sdf.ValueTypeNames.Bool),
            (
                "physxRigidBody:solverPositionIterationCount",
                self.settings.position_iterations,
                Sdf.ValueTypeNames.UInt,
            ),
            (
                "physxRigidBody:solverVelocityIterationCount",
                self.settings.velocity_iterations,
                Sdf.ValueTypeNames.UInt,
            ),
            (
                "physxRigidBody:linearDamping",
                self.settings.linear_damping,
                Sdf.ValueTypeNames.Float,
            ),
            (
                "physxRigidBody:angularDamping",
                self.settings.angular_damping,
                Sdf.ValueTypeNames.Float,
            ),
        )
        for name, value, value_type in values:
            set_attribute(self.object, name, value, value_type)

    def _configure_fixture_supports(self) -> tuple[tuple[str, ...], dict[str, Bounds]]:
        """Make imported loose fixture plates stationary and non-snagging.

        Returns:
            Support prim paths and their initial world bounds.
        """
        # This task intentionally uses collision on the robot and removable
        # chip only.  Imported scene assets (fixture, housing supports, bins,
        # and table) otherwise obstruct the spread-elbow ingress even when
        # their visual geometry is meant to be passive.
        object_path = self.object.GetPath()
        robot_path = self.stage.GetPrimAtPath(Sdf.Path(self.robot_root_path)).GetPath()
        for prim in Usd.PrimRange(self.stage.GetPseudoRoot()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            path = prim.GetPath()
            keep = path.HasPrefix(object_path) or path.HasPrefix(robot_path)
            set_attribute(
                prim,
                "physics:collisionEnabled",
                keep,
                Sdf.ValueTypeNames.Bool,
            )
        paths: list[str] = []
        for sibling in self.object.GetParent().GetChildren():
            if sibling == self.object:
                continue
            if sibling.HasAPI(UsdPhysics.RigidBodyAPI):
                for name, value, value_type in (
                    ("physics:rigidBodyEnabled", False, Sdf.ValueTypeNames.Bool),
                    ("physics:kinematicEnabled", False, Sdf.ValueTypeNames.Bool),
                    ("physics:velocity", Gf.Vec3f(0.0), Sdf.ValueTypeNames.Vector3f),
                    (
                        "physics:angularVelocity",
                        Gf.Vec3f(0.0),
                        Sdf.ValueTypeNames.Vector3f,
                    ),
                ):
                    set_attribute(sibling, name, value, value_type)
            for prim in Usd.PrimRange(sibling):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    set_attribute(
                        prim,
                        "physics:collisionEnabled",
                        False,
                        Sdf.ValueTypeNames.Bool,
                    )
            paths.append(str(sibling.GetPath()))
        support_paths = tuple(paths)
        return support_paths, {
            path: bounds_min_max(self.stage.GetPrimAtPath(Sdf.Path(path))) for path in support_paths
        }

    def _configure_collision_shapes(self) -> tuple[Usd.Prim, ...]:
        """Configure stock finger and chip meshes for reliable contact.

        Returns:
            Collision prims that require the shared material and reports.
        """
        targets: list[Usd.Prim] = []
        for side in ("l", "r"):
            pad_path = f"{self.robot_root_path}/gripper_l_finger_{side}/grasp_pad"
            if self.stage.GetPrimAtPath(Sdf.Path(pad_path)):
                self.stage.RemovePrim(pad_path)
        for prim in Usd.PrimRange(self.object):
            if prim.IsA(UsdGeom.Mesh):
                UsdPhysics.CollisionAPI.Apply(prim)
                mesh_api = (
                    UsdPhysics.MeshCollisionAPI(prim)
                    if prim.HasAPI(UsdPhysics.MeshCollisionAPI)
                    else UsdPhysics.MeshCollisionAPI.Apply(prim)
                )
                mesh_api.CreateApproximationAttr().Set("convexDecomposition")
                PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
                for name, value, value_type in (
                    ("errorPercentage", 2.0, Sdf.ValueTypeNames.Float),
                    ("hullVertexLimit", 64, Sdf.ValueTypeNames.UInt),
                    ("maxConvexHulls", 128, Sdf.ValueTypeNames.UInt),
                    ("minThickness", 0.0005, Sdf.ValueTypeNames.Float),
                    ("shrinkWrap", True, Sdf.ValueTypeNames.Bool),
                    ("voxelResolution", 1000000, Sdf.ValueTypeNames.UInt),
                ):
                    set_attribute(
                        prim,
                        f"physxConvexDecompositionCollision:{name}",
                        value,
                        value_type,
                    )
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                targets.append(prim)
        for arm in ("l", "r"):
            for side in ("l", "r"):
                collider = self.stage.GetPrimAtPath(Sdf.Path(
                    f"{self.robot_root_path}/gripper_{arm}_finger_{side}"
                    "/collisions/finger/node_STL_BINARY_"
                ))
                if collider:
                    targets.append(collider)
        return tuple(targets)

    def _configure_gripper_drives(self) -> None:
        """Replace the broken imported mimic relation with bounded drives.

        Returns:
            None.
        """
        for arm in ("l", "r"):
            mimic = self.stage.GetPrimAtPath(Sdf.Path(
                f"{self.robot_root_path}/joints/gripper_{arm}_joint_m"
            ))
            if not mimic:
                continue
            mimic.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, "rotX")
            UsdPhysics.DriveAPI.Apply(mimic, "linear")
            set_attribute(mimic, "physics:lowerLimit", 0.0, Sdf.ValueTypeNames.Float)
            set_attribute(mimic, "physics:upperLimit", 0.025, Sdf.ValueTypeNames.Float)

    def _bind_material(
        self, material: UsdShade.Material, targets: tuple[Usd.Prim, ...]
    ) -> None:
        """Bind contact material and offsets to all collision targets.

        Args:
            material: Shared grip material.
            targets: Chip and fingertip collision prims.

        Returns:
            None.
        """
        for prim in targets:
            set_attribute(prim, "physics:collisionEnabled", True, Sdf.ValueTypeNames.Bool)
            set_attribute(
                prim,
                "physxCollision:contactOffset",
                self.settings.contact_offset_m,
                Sdf.ValueTypeNames.Float,
            )
            set_attribute(
                prim,
                "physxCollision:restOffset",
                self.settings.rest_offset_m,
                Sdf.ValueTypeNames.Float,
            )
            if str(prim.GetPath()).startswith(f"{self.robot_root_path}/gripper_"):
                set_attribute(
                    prim,
                    "physxCollision:minTorsionalPatchRadius",
                    0.008,
                    Sdf.ValueTypeNames.Float,
                )
                set_attribute(
                    prim,
                    "physxCollision:torsionalPatchRadius",
                    0.010,
                    Sdf.ValueTypeNames.Float,
                )
            binding = UsdShade.MaterialBindingAPI.Apply(prim)
            try:
                binding.Bind(material, materialPurpose="physics")
            except TypeError:
                binding.Bind(material)

    def _enable_contact_reports(self, targets: tuple[Usd.Prim, ...]) -> None:
        """Enable zero-threshold PhysX contact reports on relevant prims.

        Args:
            targets: Configured chip and fingertip collision prims.

        Returns:
            None.
        """
        report_prims = [
            self.object,
            self.stage.GetPrimAtPath(Sdf.Path(self.robot_root_path)),
            *targets,
        ]
        # Report every existing robot collider while diagnosing constrained
        # arm motion.  This authors only contact-report metadata; it neither
        # creates collision geometry nor changes which pairs can collide.
        robot_root = self.stage.GetPrimAtPath(Sdf.Path(self.robot_root_path))
        report_prims.extend(
            prim
            for prim in Usd.PrimRange(robot_root)
            if prim.HasAPI(UsdPhysics.CollisionAPI)
        )
        for arm in ("l", "r"):
            for side in ("l", "r"):
                report_prims.append(
                    self.stage.GetPrimAtPath(Sdf.Path(
                        f"{self.robot_root_path}/gripper_{arm}_finger_{side}"
                    ))
                )
        for prim in report_prims:
            if not prim:
                continue
            report_api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
            for creator_name in (
                "CreateThresholdAttr",
                "CreatePhysxContactReportThresholdAttr",
            ):
                creator = getattr(report_api, creator_name, None)
                if creator is not None:
                    creator().Set(0.0)
