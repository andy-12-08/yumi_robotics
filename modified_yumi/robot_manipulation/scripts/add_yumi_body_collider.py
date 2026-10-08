"""Restore the YuMi body's URDF collision mesh in the active USD stage."""

import json
import struct
from pathlib import Path

import omni.usd
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics


PROJECT = Path(__file__).resolve().parents[1]
MESH = PROJECT.parent / "yumi" / "yumi_description" / "meshes" / "coarse" / "body.stl"
PRIM_PATH = "/World/YuMiBodyCollision"


def read_binary_stl(path):
    data = path.read_bytes()
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    expected = 84 + 50 * triangle_count
    if len(data) != expected:
        raise RuntimeError(f"Expected binary STL ({expected} bytes), got {len(data)}")
    points = []
    for index in range(triangle_count):
        row = struct.unpack_from("<12fH", data, 84 + 50 * index)
        triangle = [Gf.Vec3f(*row[offset : offset + 3]) for offset in (3, 6, 9)]
        # The imported coarse mesh overlaps both link-1 shoulder attachments.
        # Link 1 already has its own collider, so omit only that shared cap.
        if max(float(point[2]) for point in triangle) <= 0.35:
            points.extend(triangle)
    return points, len(points) // 3


stage = omni.usd.get_context().get_stage()
body = stage.GetPrimAtPath("/yumi/yumi_body")
if not body:
    raise RuntimeError("Missing /yumi/yumi_body")
points, triangle_count = read_binary_stl(MESH)
# The base is fixed, so bake its transform into a world-static collider.  This
# avoids enabling articulation-wide self collision, which makes adjacent
# gripper/link collision shapes fight at their intentional joint interfaces.
body_matrix = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(0)
points = [body_matrix.Transform(point) for point in points]
stage.RemovePrim("/yumi/yumi_body/body_collision_mesh")
mesh = UsdGeom.Mesh.Define(stage, PRIM_PATH)
mesh.CreatePointsAttr(points)
mesh.CreateFaceVertexCountsAttr([3] * triangle_count)
mesh.CreateFaceVertexIndicesAttr(list(range(3 * triangle_count)))
mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
mesh.CreateDoubleSidedAttr(False)
mesh.CreatePurposeAttr(UsdGeom.Tokens.guide)
mesh.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
prim = mesh.GetPrim()
UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
collision = UsdPhysics.MeshCollisionAPI.Apply(prim)
collision.CreateApproximationAttr().Set("none")
if prim.HasAPI(PhysxSchema.PhysxConvexDecompositionCollisionAPI):
    prim.RemoveAPI(PhysxSchema.PhysxConvexDecompositionCollisionAPI)
PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
filtered = UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel()
filtered.SetTargets([
    Sdf.Path("/yumi/yumi_link_1_l/collisions/link_1/node_STL_BINARY_"),
    Sdf.Path("/yumi/yumi_link_1_r/collisions/link_1/node_STL_BINARY_"),
])

articulation = stage.GetPrimAtPath("/yumi")
physx_articulation = PhysxSchema.PhysxArticulationAPI.Apply(articulation)
physx_articulation.CreateEnabledSelfCollisionsAttr().Set(False)

stage.GetRootLayer().Save()
result = {
    "saved_stage": stage.GetRootLayer().realPath,
    "collider_path": PRIM_PATH,
    "source_mesh": str(MESH),
    "triangles": triangle_count,
    "collision_enabled": bool(prim.GetAttribute("physics:collisionEnabled").Get()),
    "approximation": prim.GetAttribute("physics:approximation").Get(),
    "filtered_attachment_links": [str(path) for path in filtered.GetTargets()],
    "articulation_wide_self_collisions_enabled": bool(articulation.GetAttribute("physxArticulation:enabledSelfCollisions").Get()),
}
(PROJECT / ".runtime/yumi_body_collider_install.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
CONNECTOR_RESULT = result
