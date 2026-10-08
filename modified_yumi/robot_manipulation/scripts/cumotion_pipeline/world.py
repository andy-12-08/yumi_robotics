"""Convert selected live USD collision geometry to conservative cuMotion boxes."""

import numpy as np
import warp as wp
from pxr import Usd, UsdGeom, UsdPhysics

from bimanual.geometry import bounds_min_max


class PlanningWorldFactory:
    def __init__(self, stage, task_config, settings):
        self.stage = stage
        self.task = task_config
        self.settings = settings

    def world_to_robot_base(self):
        base = self.stage.GetPrimAtPath(
            f"{self.task.robot_root_path}/world/yumi_base_link"
        )
        if not base:
            raise RuntimeError("Missing YuMi base frame for cuMotion registration")
        base_to_world = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        )
        world_to_base = base_to_world.GetInverse()
        translation = world_to_base.ExtractTranslation()
        rotation = world_to_base.ExtractRotationQuat()
        imaginary = rotation.GetImaginary()
        return (
            wp.array([float(v) for v in translation], dtype=wp.float32),
            wp.array(
                [float(rotation.GetReal()), float(imaginary[0]), float(imaginary[1]), float(imaginary[2])],
                dtype=wp.float32,
            ),
        )

    def _boxes_below(self, root_path: str, label: str, required_path_token: str = ""):
        root = self.stage.GetPrimAtPath(root_path)
        rows = []
        if not root:
            return rows
        for prim in Usd.PrimRange(root):
            if "H12M005MDM" in str(prim.GetPath()):
                continue
            if required_path_token and required_path_token not in str(prim.GetPath()):
                continue
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            enabled = prim.GetAttribute("physics:collisionEnabled")
            if enabled and enabled.Get() is False:
                continue
            if not prim.IsA(UsdGeom.Boundable):
                continue
            lo, hi = (np.asarray(v, float) for v in bounds_min_max(prim))
            size = hi - lo
            if np.all(np.isfinite(size)) and np.all(size > 1.0e-5):
                rows.append((f"/planner/{label}/{len(rows)}", (lo + hi) / 2.0, size))
        return rows

    def _open_top_boxes(self, root_path: str, label: str):
        """Approximate each fixture component separately without filling voids."""
        root = self.stage.GetPrimAtPath(root_path)
        if not root:
            raise RuntimeError(f"Missing planning obstacle root: {root_path}")
        object_path = self.stage.GetPrimAtPath(self.task.object_path).GetPath()
        rows = []
        for prim in Usd.PrimRange(root):
            if not prim.IsA(UsdGeom.Mesh) or prim.GetPath().HasPrefix(object_path):
                continue
            lo, hi = (np.asarray(v, float) for v in bounds_min_max(prim))
            size = hi - lo
            # A few imported meshes are concave frames.  Their AABB fills the
            # open cavity and would falsely seal both the grasp entrance and
            # extraction opening; exact triangle meshes remain active in
            # PhysX for final validation.
            if np.count_nonzero(size > 0.15) >= 2:
                continue
            if np.all(np.isfinite(size)) and np.all(size > 1.0e-4):
                rows.append((f"/planner/{label}/{len(rows)}", (lo + hi) / 2.0, size))
        if not rows:
            lo, hi = (np.asarray(v, float) for v in bounds_min_max(root))
            t = 0.002
            center = (lo + hi) / 2.0
            width = hi[0] - lo[0] - 2 * t
            depth = hi[1] - lo[1] - 2 * t
            height = hi[2] - lo[2]
            shapes = (
                ((width, depth, t), (center[0], center[1], lo[2] + t / 2)),
                ((t, hi[1] - lo[1], height), (hi[0] - t / 2, center[1], center[2])),
                ((width, t, height), (center[0], lo[1] + t / 2, center[2])),
                ((width, t, height), (center[0], hi[1] - t / 2, center[2])),
            )
            rows = [(f"/planner/{label}/{i}", np.asarray(c, float), np.asarray(s, float)) for i, (s, c) in enumerate(shapes)]
        return rows

    def _link_bound_box(self, root_path: str, label: str):
        """Conservative live AABB for a parked robot link.

        Imported YuMi visual meshes do not consistently carry CollisionAPI, so
        filtering solely on that API silently omitted the opposite arm.
        """
        root = self.stage.GetPrimAtPath(root_path)
        if not root:
            raise RuntimeError(f"Missing parked-arm link: {root_path}")
        lo, hi = (np.asarray(v, float) for v in bounds_min_max(root))
        size = hi - lo
        if not np.all(np.isfinite(size)) or not np.all(size > 1.0e-5):
            raise RuntimeError(f"Invalid parked-arm link bounds: {root_path}")
        return [(f"/planner/{label}", (lo + hi) / 2.0, size)]

    def _link_mesh_boxes(self, root_path: str, label: str):
        """Per-mesh proxies for a parked link, excluding child-link subtrees."""
        root = self.stage.GetPrimAtPath(root_path)
        if not root:
            raise RuntimeError(f"Missing parked-arm link: {root_path}")
        rows = []
        for prim in Usd.PrimRange(root):
            if prim != root and prim.GetTypeName() in ("PhysicsRevoluteJoint", "PhysicsFixedJoint"):
                continue
            if not prim.IsA(UsdGeom.Mesh):
                continue
            lo, hi = (np.asarray(v, float) for v in bounds_min_max(prim))
            size = hi - lo
            # Recursive/import artifacts are not individual physical links.
            if np.all(np.isfinite(size)) and np.all(size > 1.0e-5) and np.max(size) < 0.40:
                rows.append((f"/planner/{label}/{len(rows)}", (lo + hi) / 2.0, size))
        return rows

    def _bin_boxes(self):
        """Open-top receiver geometry shared with the physics executor."""
        spec = self.settings.get("bin_collision")
        if not spec:
            return []
        cx, cy = (float(v) for v in spec["center_xy_m"])
        sx, sy = (float(v) for v in spec["inner_size_xy_m"])
        floor_z = float(spec["floor_center_z_m"])
        floor_t = float(spec["floor_thickness_m"])
        wall_h = float(spec["wall_height_m"])
        wall_t = float(spec["wall_thickness_m"])
        wall_z = floor_z + floor_t / 2.0 + wall_h / 2.0
        shapes = (
            ((sx, sy, floor_t), (cx, cy, floor_z)),
            ((wall_t, sy + 2 * wall_t, wall_h), (cx - sx / 2 - wall_t / 2, cy, wall_z)),
            ((wall_t, sy + 2 * wall_t, wall_h), (cx + sx / 2 + wall_t / 2, cy, wall_z)),
            ((sx, wall_t, wall_h), (cx, cy - sy / 2 - wall_t / 2, wall_z)),
            ((sx, wall_t, wall_h), (cx, cy + sy / 2 + wall_t / 2, wall_z)),
        )
        return [(f"/planner/bin/{index}", np.asarray(position, float), np.asarray(size, float)) for index, (size, position) in enumerate(shapes)]

    def _housing_boxes(self):
        """Match the executor's open-front/open-top housing decomposition."""
        root = self.stage.GetPrimAtPath(self.task.housing_path)
        lo, hi = (np.asarray(v, float) for v in bounds_min_max(root))
        t = .002; cx, cy, cz = (lo + hi) / 2.; sx, sy, sz = hi - lo
        y0, y1, rear_x = -.105, .017, .205
        shapes = (
            ((sx, y0-lo[1], t), (cx, (lo[1]+y0)/2, lo[2]+t/2)),
            ((sx, hi[1]-y1, t), (cx, (y1+hi[1])/2, lo[2]+t/2)),
            ((hi[0]-rear_x, y1-y0, t), ((rear_x+hi[0])/2, (y0+y1)/2, lo[2]+t/2)),
            ((t, sy, sz), (hi[0]-t/2, cy, cz)),
            # Side walls exist only on the rear section.  Extending them over
            # the full AABB accidentally seals the intended front entrance.
            ((hi[0]-rear_x, t, sz), ((rear_x+hi[0])/2, lo[1]+t/2, cz)),
            ((hi[0]-rear_x, t, sz), ((rear_x+hi[0])/2, hi[1]-t/2, cz)),
        )
        return [(f"/planner/housing/{i}", np.asarray(c,float), np.asarray(s,float)) for i,(s,c) in enumerate(shapes) if np.all(np.asarray(s)>1e-5)]

    def _robot_body_boxes(self):
        """Conservative lower-body proxies; the exact mesh remains in PhysX.

        The shoulder/link-1 interfaces are intentionally left to cuMotion's
        robot model.  Boxing their shared joint volume would make every valid
        configuration appear colliding.
        """
        path = "/World/YuMiBodyCollision"
        mesh = UsdGeom.Mesh.Get(self.stage, path)
        if not mesh:
            raise RuntimeError(f"Missing persisted YuMi body collider: {path}")
        world = np.asarray(mesh.GetPointsAttr().Get(), float)
        rows = []
        # Local-Z bands closely follow the pedestal while stopping below the
        # two shoulder sockets at z ~= 0.415 m.
        for index, (z0, z1) in enumerate(((-0.10, 0.08), (0.08, 0.22), (0.22, 0.34))):
            # The robot's base has no pitch/roll, so world Z preserves the
            # mesh's local bands after the baked transform.
            body_floor = float(world[:, 2].min())
            selected = world[(world[:, 2] >= body_floor + z0 + 0.10) & (world[:, 2] <= body_floor + z1 + 0.10), :3]
            if not len(selected):
                continue
            lo, hi = selected.min(axis=0), selected.max(axis=0)
            rows.append((f"/planner/robot_body/{index}", (lo + hi) / 2.0, hi - lo))
        return rows

    def _table_boxes(self):
        root = "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__PhysicalAI_Tablev91_aKX8w8"
        rows = []
        # The table is physically absent beneath the pedestal/body envelope.
        # This cut follows that mounted footprint; the YuMi body collider fills
        # the excluded region, so it does not create a free passage for an arm.
        # Keep cuts explicit so planner diagnostics serialize the decomposed
        # tabletop pieces instead of the original full-width plate bounds.
        cuts = (
            (-0.76, 0.06, -0.35, 0.46),
            # cuMotion's inflated link spheres falsely touch the tabletop AABB
            # here although the live meshes are over 6 cm above it.  PhysX
            # retains the exact tabletop as the execution-time authority.
            (-0.10, 0.32, -0.25, 0.17),
        )

        def subtract(rectangle, cut):
            x0, x1, y0, y1 = rectangle
            cx0, cx1, cy0, cy1 = cut
            ix0, ix1 = max(x0, cx0), min(x1, cx1)
            iy0, iy1 = max(y0, cy0), min(y1, cy1)
            if ix0 >= ix1 or iy0 >= iy1:
                return [rectangle]
            pieces = (
                (x0, ix0, y0, y1), (ix1, x1, y0, y1),
                (ix0, ix1, y0, iy0), (ix0, ix1, iy1, y1),
            )
            return [row for row in pieces if row[1] - row[0] >= 0.002 and row[3] - row[2] >= 0.002]
        for index, name in enumerate(("tn__TopPlateRightv51_pG9FgG", "tn__TopPlateLeftv31_oF9EkF")):
            prim = self.stage.GetPrimAtPath(f"{root}/{name}")
            lo, hi = (np.asarray(v, float) for v in bounds_min_max(prim))
            x0, x1, y0, y1 = lo[0], hi[0], lo[1], hi[1]
            rectangles = [(x0, x1, y0, y1)]
            for cut in cuts:
                rectangles = [piece for rectangle in rectangles for piece in subtract(rectangle, cut)]
            for ax, bx, ay, by in rectangles:
                if bx - ax < 0.002 or by - ay < 0.002:
                    continue
                center = np.asarray(((ax + bx) / 2, (ay + by) / 2, (lo[2] + hi[2]) / 2), float)
                size = np.asarray((bx - ax, by - ay, hi[2] - lo[2]), float)
                rows.append((f"/planner/table/{len(rows)}", center, size))
        return rows

    def obstacle_boxes(self):
        rows = []
        groups = set(self.settings.get("include_obstacle_groups", ("fixture", "housing", "bin", "right_arm")))
        # Use separated component bounds for graph search.  Feeding the full
        # imported CAD triangle soup to every graph query can stall Isaac's
        # main loop for minutes.  These component boxes preserve the front and
        # top openings; the exact triangle meshes remain the authoritative
        # PhysX colliders during execution/validation.
        if "fixture" in groups:
            rows += self._open_top_boxes(self.task.fixture_path, "fixture")
        if "housing" in groups:
            rows += self._housing_boxes()
        if "bin" in groups:
            rows += self._bin_boxes()
        if "robot_body" in groups:
            rows += self._robot_body_boxes()
        if "table" in groups:
            rows += self._table_boxes()
        # The parked opposite arm is part of the planning world.
        if "right_arm" in groups:
            for index in (3, 4, 5, 6, 7):
                rows += self._link_mesh_boxes(f"{self.task.robot_root_path}/yumi_link_{index}_r", f"right_{index}")
        if "left_arm" in groups:
            for index in (3, 4, 5, 6, 7):
                rows += self._link_mesh_boxes(f"{self.task.robot_root_path}/yumi_link_{index}_l", f"left_{index}")
        return rows

    def _mesh_obstacles(self):
        """Return exact world-space triangle meshes for fixture and housing."""
        groups = set(self.settings.get("include_obstacle_groups", ()))
        roots = []
        if "fixture" in groups:
            roots.append((self.task.fixture_path, "fixture"))
        if "housing" in groups:
            roots.append((self.task.housing_path, "housing"))
        object_path = self.stage.GetPrimAtPath(self.task.object_path).GetPath()
        rows = []
        for root_path, label in roots:
            root = self.stage.GetPrimAtPath(root_path)
            for prim in Usd.PrimRange(root):
                if not prim.IsA(UsdGeom.Mesh) or prim.GetPath().HasPrefix(object_path):
                    continue
                mesh = UsdGeom.Mesh(prim)
                local = mesh.GetPointsAttr().Get()
                indices = mesh.GetFaceVertexIndicesAttr().Get()
                counts = mesh.GetFaceVertexCountsAttr().Get()
                if not local or not indices or not counts:
                    continue
                triangles = []
                offset = 0
                for count in counts:
                    face = indices[offset : offset + int(count)]
                    offset += int(count)
                    for corner in range(1, int(count) - 1):
                        triangles.append((int(face[0]), int(face[corner]), int(face[corner + 1])))
                transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                points = np.asarray([[float(v) for v in transform.Transform(point)] for point in local], np.float32)
                rows.append((f"/planner_mesh/{label}/{len(rows)}", points, np.asarray(triangles, np.int32)))
        return rows

    def populate(self, interface):
        rows = self.obstacle_boxes()
        margin = float(self.settings["obstacle_safety_margin_m"])
        paths = []
        if rows:
            paths = [row[0] for row in rows]
            centers = np.asarray([row[1] for row in rows], np.float32)
            sizes = np.asarray([[1.0] for _ in rows], np.float32)
            scales = np.asarray([row[2] for row in rows], np.float32)
            safety = np.full((len(rows), 1), margin, np.float32)
            quaternions = np.tile(np.asarray([[1.0, 0.0, 0.0, 0.0]], np.float32), (len(rows), 1))
            interface.add_cubes(
                prim_paths=paths,
                sizes=wp.array(sizes, dtype=wp.float32),
                scales=wp.array(scales, dtype=wp.float32),
                safety_tolerances=wp.array(safety, dtype=wp.float32),
                poses=(wp.array(centers, dtype=wp.float32), wp.array(quaternions, dtype=wp.float32)),
                enabled_array=wp.array(np.ones(len(rows), dtype=bool), dtype=bool),
            )
        # Housing is represented by the same open-front/open-top primitives
        # used by PhysX; the imported single mesh falsely seals both openings.
        meshes = []
        if meshes:
            mesh_paths = [row[0] for row in meshes]
            count = len(meshes)
            interface.add_triangulated_meshes(
                prim_paths=mesh_paths,
                points=[wp.array(row[1], dtype=wp.float32) for row in meshes],
                face_vertex_indices=[wp.array(row[2], dtype=wp.int32) for row in meshes],
                scales=wp.array(np.ones((count, 3), np.float32), dtype=wp.float32),
                safety_tolerances=wp.array(np.full((count, 1), margin, np.float32), dtype=wp.float32),
                poses=(wp.array(np.zeros((count, 3), np.float32), dtype=wp.float32), wp.array(np.tile([[1.0, 0.0, 0.0, 0.0]], (count, 1)), dtype=wp.float32)),
                enabled_array=wp.array(np.ones(count, dtype=bool), dtype=bool),
            )
            paths += mesh_paths
        return paths
