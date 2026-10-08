"""Remove helper geometry and enable only authored robot/object collision meshes."""
import omni.usd
from pxr import PhysxSchema, Sdf, UsdPhysics
from bimanual.configuration import load_config
from pathlib import Path

project=Path(__file__).resolve().parents[1];config=load_config(project/"config/bimanual_pick_place.json")
stage=omni.usd.get_context().get_stage();removed=[];enabled=[]
# The imported mirrored jaw cannot be both mimic-driven and independently
# position-driven.  Keep the existing joints, remove only that conflicting API.
for arm in ("l","r"):
    joint=stage.GetPrimAtPath(f"/yumi/joints/gripper_{arm}_joint_m")
    if joint:
        joint.RemoveAPI(PhysxSchema.PhysxMimicJointAPI,"rotX")
        UsdPhysics.DriveAPI.Apply(joint,"linear")
        (joint.GetAttribute("physics:lowerLimit") or joint.CreateAttribute("physics:lowerLimit",Sdf.ValueTypeNames.Float)).Set(0.0)
        (joint.GetAttribute("physics:upperLimit") or joint.CreateAttribute("physics:upperLimit",Sdf.ValueTypeNames.Float)).Set(0.025)
for path in (
    "/World/PickableChip",
    config.object_path+"/Body1/dynamic_collision_proxy",
    "/yumi/gripper_l_finger_l/flat_grasp_pad",
    "/yumi/gripper_l_finger_r/flat_grasp_pad",
    "/yumi/gripper_l_finger_l/contact_insert",
    "/yumi/gripper_l_finger_r/contact_insert",
    "/yumi/gripper_l_finger_l/physical_rim_pad",
    "/yumi/gripper_l_finger_r/physical_rim_pad",
    config.fixture_path+"/open_top_collision",
    config.housing_path+"/open_top_collision",
    "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__Binv51_f6x5/open_top_collision",
    "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__Binv52_f6x5/open_top_collision",
    "/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__Binv53_f6x5/open_top_collision",
):
    if stage.GetPrimAtPath(path):stage.RemovePrim(path);removed.append(path)

for root_path in (config.object_path, config.fixture_path, config.housing_path):
    root=stage.GetPrimAtPath(root_path)
    if root_path!=config.object_path and root.HasAPI(UsdPhysics.RigidBodyAPI):
        root.RemoveAPI(UsdPhysics.RigidBodyAPI)
    for prim in stage.Traverse():
        path=str(prim.GetPath())
        if not path.startswith(root_path+"/") or prim.GetTypeName()!="Mesh":
            continue
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
        # Exact authored mesh for the static casing keeps its real open top/front.
        # The pickable object is dynamic and therefore uses convex decomposition.
        approximation="sdf" if root_path==config.object_path else "none"
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set(approximation)
        if root_path==config.object_path:
            sdf=PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(prim)
            sdf.CreateSdfResolutionAttr().Set(256)
        enabled.append(path)
for bin_name in ("tn__Binv51_f6x5","tn__Binv52_f6x5","tn__Binv53_f6x5"):
    root_path=f"/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/{bin_name}"
    for prim in stage.Traverse():
        path=str(prim.GetPath())
        if path.startswith(root_path+"/") and prim.GetTypeName()=="Mesh":
            UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("none")
            enabled.append(path)
for finger in ("finger_l","finger_r"):
    collision=stage.GetPrimAtPath(f"/yumi/gripper_l_{finger}/collisions/finger/node_STL_BINARY_")
    UsdPhysics.CollisionAPI.Apply(collision).CreateCollisionEnabledAttr().Set(True)
    mesh=stage.GetPrimAtPath(str(collision.GetPath())+"/mesh")
    UsdPhysics.CollisionAPI.Apply(mesh).CreateCollisionEnabledAttr().Set(True)
    UsdPhysics.MeshCollisionAPI.Apply(mesh).CreateApproximationAttr().Set("convexHull")
    enabled.extend((str(collision.GetPath()),str(mesh.GetPath())))
CONNECTOR_RESULT={"accepted":True,"removed":removed,"enabled_native_colliders":enabled}
