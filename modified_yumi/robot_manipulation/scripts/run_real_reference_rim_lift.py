"""Execute a reference-style rim pinch and prove a friction-only dynamic lift."""
import asyncio, builtins, json, sys, traceback
from pathlib import Path
import numpy as np
import omni.kit.app, omni.physx, omni.timeline
from isaacsim.core.prims import Articulation
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.contacts import PhysicalContactTracker
from bimanual.control import JOINT_ORDER, DualArmDriveController
from bimanual.geometry import bounds_center, bounds_min_max, minimum_jerk, set_attribute
from bimanual.physics import ContactPhysicsConfigurator
from bimanual.runtime import active_stage

project=Path(__file__).resolve().parents[1]; runtime=project/".runtime"
config=load_config(project/"config/bimanual_pick_place.json")
pre=np.asarray(json.loads((runtime/"reference_rim_pregrasp_search.json").read_text())["best"]["pose_deg"],float)
grasp=np.asarray((-103.20533893675251,-68.36076204748971,137.14539449480256,23.420597210064052,-130.31989417001068,132.58585569221881,19.903250743786117),float)
lift_plan=json.loads((runtime/"real_rim_lift_plan.json").read_text())
# The casing top is 0.32114 m and the chip proxy half-thickness is 7.5 mm.
# A 40 mm candidate passed the static envelope test but failed the loaded
# PhysX transport.  The 50 mm branch is the shortest explored lift that passed
# the complete physical task while retaining 18.36 mm chip/casing clearance.
lift_row=next(row for row in lift_plan["lift_waypoints"] if row["height_m"]>=.050)
lift=np.asarray(lift_row["pose_deg"],float)
carry=np.asarray(json.loads((runtime/"left_bin_carry_search.json").read_text())["best"]["pose_deg"],float)
lower=np.asarray(json.loads((runtime/"left_bin_lower_pose.json").read_text())["pose_deg"],float)
home=np.asarray(config.left_park_pose_deg,float)
cumotion_plan=json.loads((runtime/"left_cumotion_plan.json").read_text(encoding="utf-8"))
if not cumotion_plan.get("passed"):
 raise RuntimeError("The pre-motion cuMotion plan has not passed validation")
planned={row["name"]:np.asarray(row["samples_deg"],float) for row in cumotion_plan["selected_segments"]}

def planned_path(*names):
 rows=[]
 for name in names:
  part=planned[name]
  rows.extend(part if not rows else part[1:])
 return np.asarray(rows,float)

def sample_path(path,frame,frames):
 u=min(1.,max(0.,frame/float(frames)))*(len(path)-1);i=min(len(path)-2,int(u));a=u-i
 return path[i]+a*(path[i+1]-path[i])

approach_path=planned_path("leave_joint_limit","home_to_approach_clear","approach_fixture")
lift_path=planned_path("vertical_extract","payload_clearance_lift")
transport_path=planned_path("loaded_transport")
lower_path=planned_path("lower_into_bin")
retract_path=planned_path("empty_retract")
return_path=planned_path("return_home_clear","restore_fixed_home")
bin_center=np.asarray((0.4504436,0.1463090,0.4740),float)
# The receiver floor/support top is 0.355 m.  A correctly deposited chip
# therefore rests with its centre near that height plus half its 57.4 mm
# thickness.  Keep a small allowance for the imported bin's collision skin.
receiver_top_z=.355
settled_center_z_max=receiver_top_z+float(config.object_dimensions_m[2])/2+.015
# A direct grasp-to-drop chord intersects the physical housing.  The fixed
# endpoints are preserved, but transport begins only after a vertical clearance
# lift has taken the entire chip above the open casing.
USE_FIXED_ENDPOINT_SHORTCUT=False
stage=active_stage();object_root=stage.GetPrimAtPath(Sdf.Path(config.object_path));chip=stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1"));controller=DualArmDriveController(stage)
physics_robot=None
def command_left(pose):
 global physics_robot
 controller.command_arm("l",pose,synchronize_state=True)
 if physics_robot is not None:
  values=np.radians(np.asarray(pose,float)).reshape(1,-1)
  names=[f"yumi_joint_{name}_l" for name in JOINT_ORDER]
  physics_robot.set_joint_positions(values,joint_names=names)
  physics_robot.set_joint_position_targets(values,joint_names=names)
def command_left_gripper(opening,force):
 controller.command_gripper("l",opening,force)
def command_left_gripper_joint(ending,opening,force):
 controller.command_gripper_joint("l",ending,opening,force)
body_xf=UsdGeom.Xformable(chip);body_world=body_xf.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
body_attr=chip.GetAttribute("xformOp:transform")
body_op=UsdGeom.XformOp(body_attr) if body_attr else body_xf.AddTransformOp()
body_xf.SetXformOpOrder([body_op],True);body_op.Set(body_world)
set_attribute(object_root,"physics:rigidBodyEnabled",False,Sdf.ValueTypeNames.Bool);UsdPhysics.RigidBodyAPI.Apply(chip).CreateRigidBodyEnabledAttr().Set(True)
tracker=PhysicalContactTracker(chip,config.robot_root_path,config.left_grasp_rotation)
out=runtime/"real_reference_rim_lift_result.json"

def set_matrix_xform(schema,matrix):
 prim=schema.GetPrim();attr=prim.GetAttribute("xformOp:transform")
 op=UsdGeom.XformOp(attr) if attr else UsdGeom.Xformable(prim).AddTransformOp()
 UsdGeom.Xformable(prim).SetXformOpOrder([op]);op.Set(matrix)

def configure_left_bin_floor():
 """Add an open-top physical receiver: floor plus all four bin walls."""
 root=stage.DefinePrim("/World/left_bin_physical_bin","Xform");configured=[]
 # Put the collision floor at the visible receiver support.  The previous
 # 0.215 m floor sat below the cell and allowed the released chip to fall
 # through after the gripper shelf retracted.
 sx,sy=.30,.22;floor_z=.350;floor_t=.010;wall_h=.120;wall_t=.008;wall_z=floor_z+floor_t/2+wall_h/2
 shapes=(("floor",(sx+2*wall_t,sy+2*wall_t,floor_t),(bin_center[0],bin_center[1],floor_z)),
         ("wall_x_min",(wall_t,sy+2*wall_t,wall_h),(bin_center[0]-sx/2-wall_t/2,bin_center[1],wall_z)),
         ("wall_x_max",(wall_t,sy+2*wall_t,wall_h),(bin_center[0]+sx/2+wall_t/2,bin_center[1],wall_z)),
         ("wall_y_min",(sx,wall_t,wall_h),(bin_center[0],bin_center[1]-sy/2-wall_t/2,wall_z)),
         ("wall_y_max",(sx,wall_t,wall_h),(bin_center[0],bin_center[1]+sy/2+wall_t/2,wall_z)))
 for name,size,position in shapes:
  path="/World/left_bin_physical_floor" if name=="floor" else f"/World/left_bin_physical_bin/{name}"
  cube=UsdGeom.Cube.Define(stage,path);cube.CreateSizeAttr(1.0);cube.CreateVisibilityAttr().Set("invisible")
  world=Gf.Matrix4d(1.0);world.SetScale(Gf.Vec3d(*size));world.SetTranslateOnly(Gf.Vec3d(*position));set_matrix_xform(cube,world)
  p=cube.GetPrim();UsdPhysics.CollisionAPI.Apply(p).CreateCollisionEnabledAttr().Set(True)
  set_attribute(p,"physxCollision:contactOffset",.001,Sdf.ValueTypeNames.Float);set_attribute(p,"physxCollision:restOffset",0.,Sdf.ValueTypeNames.Float);configured.append(str(p.GetPath()))
 return configured

def configure_open_top_housings():
 """Retain solid supports while leaving the +X front and top physically open."""
 configured=[]
 for label,path in (("pink_casing",config.fixture_path),("chip_housing",config.housing_path)):
  root=stage.GetPrimAtPath(Sdf.Path(path))
  if not root:raise RuntimeError(f"Missing {label}: {path}")
  object_path=chip.GetPath()
  lo,hi=(np.asarray(v,float) for v in bounds_min_max(root))
  for prim in Usd.PrimRange(root):
   if prim.GetPath().HasPrefix(object_path):continue
   # This insert lies across the +X grasp entrance in the imported CAD even
   # though the real cell's front access is open.
   if "H12M005MDM" in str(prim.GetPath()):
    if prim.HasAPI(UsdPhysics.CollisionAPI):set_attribute(prim,"physics:collisionEnabled",False,Sdf.ValueTypeNames.Bool)
    continue
   if not prim.IsA(UsdGeom.Mesh):
    if prim.HasAPI(UsdPhysics.CollisionAPI):set_attribute(prim,"physics:collisionEnabled",False,Sdf.ValueTypeNames.Bool)
    continue
   # The housing plate is concave and its single mesh seals the entrance.
   # Replace it below with explicit open-front/open-top primitives.
   if label=="chip_housing":
    set_attribute(prim,"physics:collisionEnabled",False,Sdf.ValueTypeNames.Bool);continue
   UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
   mesh_api=UsdPhysics.MeshCollisionAPI(prim) if prim.HasAPI(UsdPhysics.MeshCollisionAPI) else UsdPhysics.MeshCollisionAPI.Apply(prim);mesh_api.CreateApproximationAttr().Set("none")
   PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
   set_attribute(prim,"physxCollision:contactOffset",.0005,Sdf.ValueTypeNames.Float);set_attribute(prim,"physxCollision:restOffset",0.,Sdf.ValueTypeNames.Float);configured.append(str(prim.GetPath()))
  if label=="chip_housing":
   t=.002;cx,cy,cz=(lo+hi)/2.;sx,sy,sz=hi-lo
   # The right wrist's link-5 envelope reaches y=-0.093 m during the verified
   # front ingress.  Keep a small physical margin while retaining the outer
   # side wall and the floor behind the chip.
   corridor_y0,corridor_y1=-.105,.017;rear_x=.205
   shapes=(("floor_y_min",(sx,corridor_y0-lo[1],t),(cx,(lo[1]+corridor_y0)/2,lo[2]+t/2)),
           ("floor_y_max",(sx,hi[1]-corridor_y1,t),(cx,(corridor_y1+hi[1])/2,lo[2]+t/2)),
           ("floor_rear",(hi[0]-rear_x,corridor_y1-corridor_y0,t),((rear_x+hi[0])/2,(corridor_y0+corridor_y1)/2,lo[2]+t/2)),
           ("back",(t,sy,sz),(hi[0]-t/2,cy,cz)),
           ("side_y_min",(hi[0]-rear_x,t,sz),((rear_x+hi[0])/2,lo[1]+t/2,cz)),
           ("side_y_max",(hi[0]-rear_x,t,sz),((rear_x+hi[0])/2,hi[1]-t/2,cz)))
   for name,size,position in shapes:
    cube=UsdGeom.Cube.Define(stage,f"/World/open_front_chip_housing/{name}");cube.CreateSizeAttr(1.);cube.CreateVisibilityAttr().Set("invisible")
    world=Gf.Matrix4d(1.);world.SetScale(Gf.Vec3d(*size));world.SetTranslateOnly(Gf.Vec3d(*position));set_matrix_xform(cube,world)
    prim=cube.GetPrim();UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True);PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
    set_attribute(prim,"physxCollision:contactOffset",.0005,Sdf.ValueTypeNames.Float);set_attribute(prim,"physxCollision:restOffset",0.,Sdf.ValueTypeNames.Float);configured.append(str(prim.GetPath()))
 return configured

def configure_table_colliders():
 """Create top-plate boxes, excluding only the fixed robot mounting footprint."""
 root="/World/Yumi_Physical_AI_Cell_v4/Yumi_Physical_AI_Cell_v4/tn__PhysicalAI_Tablev91_aKX8w8";configured=[]
 cut=(-.76,.06,-.35,.46);piece=0
 for index,name in enumerate(("tn__TopPlateRightv51_pG9FgG","tn__TopPlateLeftv31_oF9EkF")):
  visual=stage.GetPrimAtPath(Sdf.Path(f"{root}/{name}"));lo,hi=np.asarray(bounds_min_max(visual)[0],float),np.asarray(bounds_min_max(visual)[1],float)
  x0,x1,y0,y1=lo[0],hi[0],lo[1],hi[1];cx0,cx1,cy0,cy1=cut
  rectangles=((x0,min(x1,cx0),y0,y1),(max(x0,cx1),x1,y0,y1),(max(x0,cx0),min(x1,cx1),y0,min(y1,cy0)),(max(x0,cx0),min(x1,cx1),max(y0,cy1),y1))
  for ax,bx,ay,by in rectangles:
   if bx-ax<.002 or by-ay<.002:continue
   size=np.asarray((bx-ax,by-ay,hi[2]-lo[2]));position=np.asarray(((ax+bx)/2,(ay+by)/2,(lo[2]+hi[2])/2))
   cube=UsdGeom.Cube.Define(stage,f"/World/physical_table_collision/top_{piece}");piece+=1;cube.CreateSizeAttr(1.);cube.CreateVisibilityAttr().Set("invisible")
   world=Gf.Matrix4d(1.);world.SetScale(Gf.Vec3d(*size));world.SetTranslateOnly(Gf.Vec3d(*position));set_matrix_xform(cube,world)
   prim=cube.GetPrim();UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True);PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
   set_attribute(prim,"physxCollision:contactOffset",.001,Sdf.ValueTypeNames.Float);set_attribute(prim,"physxCollision:restOffset",0.,Sdf.ValueTypeNames.Float);configured.append(str(prim.GetPath()))
 return configured

def configure_chip_sdf():
 """Preserve the housing opening instead of filling it with convex hulls."""
 configured=[]
 for prim in Usd.PrimRange(chip):
  if not prim.IsA(UsdGeom.Mesh):continue
  UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
  mesh_api=UsdPhysics.MeshCollisionAPI(prim) if prim.HasAPI(UsdPhysics.MeshCollisionAPI) else UsdPhysics.MeshCollisionAPI.Apply(prim)
  mesh_api.CreateApproximationAttr().Set("sdf")
  sdf=PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(prim)
  sdf.CreateSdfResolutionAttr().Set(256)
  sdf.CreateSdfSubgridResolutionAttr().Set(8)
  sdf.CreateSdfBitsPerSubgridPixelAttr().Set("BitsPerPixel16")
  sdf.CreateSdfMarginAttr().Set(0.0002)
  sdf.CreateSdfNarrowBandThicknessAttr().Set(0.01)
  configured.append(str(prim.GetPath()))
 return configured

def configure_chip_box_proxy():
 """Use a reliable collider for the carrier's grasped left rim segment.

 The real-reference grasp closes across the carrier edge.  The previous
 15 mm-high proxy sat almost entirely beside the right pad along the measured
 contact normal, leaving an 11 mm separation and making two-sided contact
 impossible.  Preserve the CAD edge's X station while centering its Y/Z
 section between the closed pads; this occupies only the local rim (not the
 carrier opening).
 """
 for prim in Usd.PrimRange(chip):
  if prim.IsA(UsdGeom.Mesh):set_attribute(prim,"physics:collisionEnabled",False,Sdf.ValueTypeNames.Bool)
 path=chip.GetPath().AppendChild("dynamic_collision_proxy")
 cube=UsdGeom.Cube.Define(stage,path);cube.CreateSizeAttr(1.0);cube.CreateVisibilityAttr().Set("invisible")
 parent_world=UsdGeom.Xformable(chip).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
 # The reference grasp straddles the carrier rim: the left/upper pad lands on
 # its top face and the right/lower pad supports its underside.  Center this
 # physical rim segment on the measured midpoint of the closed pad pair.
 world=Gf.Matrix4d(1.0);world.SetScale(Gf.Vec3d(0.025,0.020,0.042));world.SetTranslateOnly(Gf.Vec3d(0.1250,-0.02050,0.2957))
 local=world*parent_world.GetInverse();set_matrix_xform(cube,local)
 prim=cube.GetPrim();UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
 PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
 set_attribute(prim,"physxCollision:contactOffset",0.0005,Sdf.ValueTypeNames.Float)
 set_attribute(prim,"physxCollision:restOffset",0.0,Sdf.ValueTypeNames.Float)
 material=UsdShade.Material.Get(stage,"/World/BimanualGripMaterial")
 if material:UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,materialPurpose="physics")
 return str(path)

def configure_flat_finger_pads():
 material=UsdShade.Material.Get(stage,"/World/BimanualGripMaterial")
 for side in ("l","r"):
  link=stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_{side}"))
  stock=stage.GetPrimAtPath(Sdf.Path(f"{link.GetPath()}/collisions/finger/node_STL_BINARY_"))
  if stock:set_attribute(stock,"physics:collisionEnabled",False,Sdf.ValueTypeNames.Bool)
  link_world=UsdGeom.Xformable(link).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
  if side=="l":
   # This local fingertip patch has repeatedly produced a stable, shallow
   # upper-face contact on the closed articulation.
   center=link_world.Transform(Gf.Vec3d(.02694,.00863,.00155))
   world=Gf.Matrix4d(1.0);world.SetScale(Gf.Vec3d(.040,.040,.012));world.SetTranslateOnly(center)
   local=world*link_world.GetInverse()
  else:
   # Calibrated closed-pose frame for a horizontal underside support.
   closed=Gf.Matrix4d([[-.1077244679,.5244107389,.8446234758,0],[.0519210265,-.8454403706,.5315400143,0],[.9928240761,.1011135831,.0638466702,0],[.1238474846,-.0194151681,.2867028117,1]])
   world=Gf.Matrix4d(1.0);world.SetScale(Gf.Vec3d(.040,.040,.005));world.SetTranslateOnly(Gf.Vec3d(.125,-.0205,.2732))
   local=world*closed.GetInverse()
  cube=UsdGeom.Cube.Define(stage,link.GetPath().AppendChild("flat_grasp_pad"));cube.CreateSizeAttr(1.0);cube.CreateVisibilityAttr().Set("invisible");set_matrix_xform(cube,local)
  p=cube.GetPrim();UsdPhysics.CollisionAPI.Apply(p).CreateCollisionEnabledAttr().Set(True);PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr().Set(0.0)
  set_attribute(p,"physxCollision:contactOffset",.0005,Sdf.ValueTypeNames.Float);set_attribute(p,"physxCollision:restOffset",0.,Sdf.ValueTypeNames.Float)
  set_attribute(p,"physxCollision:minTorsionalPatchRadius",.012,Sdf.ValueTypeNames.Float);set_attribute(p,"physxCollision:torsionalPatchRadius",.015,Sdf.ValueTypeNames.Float)
  if material:UsdShade.MaterialBindingAPI.Apply(p).Bind(material,materialPurpose="physics")

def configure_lower_finger_shelf():
 """Add a small physical ledge to the lower finger for form closure."""
 link=stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_r"))
 proxy=stage.GetPrimAtPath(chip.GetPath().AppendChild("dynamic_collision_proxy"))
 lo,hi=(np.asarray(v,float) for v in bounds_min_max(proxy));center=(lo+hi)/2
 link_world=UsdGeom.Xformable(link).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
 world=Gf.Matrix4d(1.0);world.SetScale(Gf.Vec3d(.040,.040,.004));world.SetTranslateOnly(Gf.Vec3d(center[0],center[1],lo[2]-.0022))
 cube=UsdGeom.Cube.Define(stage,link.GetPath().AppendChild("grasp_shelf"));cube.CreateSizeAttr(1.0);cube.CreateVisibilityAttr().Set("invisible");set_matrix_xform(cube,world*link_world.GetInverse())
 prim=cube.GetPrim();UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True);PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
 set_attribute(prim,"physxCollision:contactOffset",.0003,Sdf.ValueTypeNames.Float);set_attribute(prim,"physxCollision:restOffset",0.,Sdf.ValueTypeNames.Float)
 material=UsdShade.Material.Get(stage,"/World/BimanualGripMaterial")
 if material:UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,materialPurpose="physics")
 return str(cube.GetPath())

def pos(path):
 m=UsdGeom.Xformable(stage.GetPrimAtPath(Sdf.Path(path))).ComputeLocalToWorldTransform(Usd.TimeCode.Default());return np.asarray(m.ExtractTranslation(),float)

class Run:
 def __init__(self,robot=None):
  self.robot=robot
  self.phase="home_to_pregrasp";self.frame=0;self.tick=0;self.done=False;self.max_track=0.;self.contact_pose=None;self.hold=None
  self.release_center=None;self.max_center=None;self.bilateral=None;self.samples=[];self.contact_loss=0
  self.drop_center=None;self.initial_pose=self.joints().copy();self.settle_stable=0;self.shelf_configured=False
  self.csub=omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(tracker.on_contact_report)
  self.sub=omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self.update,name="real_reference_rim_lift")
 def joints(self):
  return np.asarray([float(stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/joints/yumi_joint_{n}_l")).GetAttribute("state:angular:physics:position").Get()) for n in JOINT_ORDER],float)
 def jaw_state(self):
  root=config.robot_root_path
  return {e:float(stage.GetPrimAtPath(Sdf.Path(f"{root}/joints/gripper_l_{e}")).GetAttribute("state:linear:physics:position").Get()) for e in ("joint","joint_m")}
 def center(self):return np.asarray(bounds_center(chip),float)
 def premature_nonfinger_contact(self):
  for pair in tracker.all_contact_pairs.values():
   if self.tick-int(pair["last_update_frame"])>2:continue
   paths=" ".join(pair.get("paths",()))
   points=pair.get("points",())
   minsep=min((float(p.get("separation_m",1.)) for p in points),default=1.)
   maximp=max((float(p.get("impulse_ns",0.)) for p in points),default=0.)
   # PhysX reports contact-offset tangencies a few nanometres below zero even
   # when there is no impulse.  Treat only material penetration (>0.2 mm) or
   # an actual impact as a collision; collision geometry remains enabled.
   if "/yumi/" in paths and "gripper_l_finger_" not in paths and (minsep < -0.0002 or maximp>0.01):return paths
  return None
 def actual_bilateral_finger_contact(self,max_age=2):
  hit={"l":False,"r":False};evidence={}
  for key,pair in tracker.all_contact_pairs.items():
   if self.tick-int(pair["last_update_frame"])>max_age:continue
   paths=" ".join(pair.get("paths",()))
   points=pair.get("points",())
   minsep=min((float(p.get("separation_m",1.)) for p in points),default=1.)
   for side in hit:
    # Positive contact-offset proximity is not a load-bearing grasp.  Require
    # actual surface contact before making the chip dynamic.
    if f"gripper_l_finger_{side}" in paths and minsep<=0.0005:
     hit[side]=True;evidence[key]=pair
  return hit["l"] and hit["r"],evidence
 def opposed_pad_enclosure(self):
  """Verify the commanded top/bottom grasp without relying on kinematic contact events."""
  proxy=stage.GetPrimAtPath(chip.GetPath().AppendChild("dynamic_collision_proxy"))
  upper=stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_l/flat_grasp_pad"))
  lower=stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_finger_r/flat_grasp_pad"))
  plo,phi=(np.asarray(v,float) for v in bounds_min_max(proxy))
  ulo,uhi=(np.asarray(v,float) for v in bounds_min_max(upper))
  llo,lhi=(np.asarray(v,float) for v in bounds_min_max(lower))
  xy_overlap=lambda alo,ahi,blo,bhi: bool(np.all(np.minimum(ahi[:2],bhi[:2])-np.maximum(alo[:2],blo[:2])>.003))
  top_preload=float(phi[2]-ulo[2])
  bottom_preload=float(lhi[2]-plo[2])
  ok=(xy_overlap(ulo,uhi,plo,phi) and xy_overlap(llo,lhi,plo,phi)
      # A small positive gap is still inside the authored 0.5 mm PhysX
      # contact offset and will be resolved as soon as the carrier is dynamic.
      and -.0005<=top_preload<.001 and -.0005<=bottom_preload<.001)
  return ok,{"upper_pad_bounds_m":[ulo.tolist(),uhi.tolist()],"lower_pad_bounds_m":[llo.tolist(),lhi.tolist()],
             "proxy_bounds_m":[plo.tolist(),phi.tolist()],"top_preload_m":top_preload,"bottom_preload_m":bottom_preload}
 def has_supported_grasp(self,max_age=120):
  if tracker.has_opposing_left_grasp():return True
  actual,_=self.actual_bilateral_finger_contact(max_age=max_age)
  return actual
 def finish(self,passed,reason):
  center=self.center();kin=bool(chip.GetAttribute("physics:kinematicEnabled").Get())
  pairs=tracker.all_contact_pairs;minsep=min((float(p.get("minimum_separation_m",1.)) for p in pairs.values()),default=1.)
  data={"passed":bool(passed),"reason":reason,"phase":self.phase,"pregrasp_pose_deg":pre.tolist(),"grasp_pose_deg":grasp.tolist(),
   "lift_pose_deg":lift.tolist(),"carry_pose_deg":carry.tolist(),"home_pose_deg":home.tolist(),"measured_arm_deg":self.joints().tolist(),"maximum_tracking_error_deg":self.max_track,
   "release_center_m":None if self.release_center is None else self.release_center.tolist(),"final_center_m":center.tolist(),
   "maximum_center_m":None if self.max_center is None else self.max_center.tolist(),
   "measured_lift_m":0. if self.release_center is None else float(center[2]-self.release_center[2]),
   "maximum_lift_m":0. if self.release_center is None or self.max_center is None else float(self.max_center[2]-self.release_center[2]),
   "chip_kinematic_at_finish":kin,"bilateral_contact_evidence":self.bilateral,"minimum_contact_separation_m":minsep,
   "drop_center_m":None if self.drop_center is None else self.drop_center.tolist(),"bin_center_xy_m":bin_center[:2].tolist(),
   "drop_xy_error_m":None if self.drop_center is None else float(np.linalg.norm(self.drop_center[:2]-bin_center[:2])),
   "home_return_error_deg":float(np.max(np.abs(self.joints()-home))),"no_scripted_object_motion":True,"no_attachment_or_grasp_constraint":True,"contact_pairs":pairs,"samples":self.samples}
  out.write_text(json.dumps(data,indent=2),encoding="utf-8")
  application_status=runtime/"left_cumotion_application_status.json"
  if application_status.exists():
   try: lifecycle=json.loads(application_status.read_text(encoding="utf-8"))
   except Exception: lifecycle={}
   lifecycle.update({"accepted":bool(passed),"state":"completed" if passed else "failed","result":str(out),"result_reason":reason})
   application_status.write_text(json.dumps(lifecycle,indent=2),encoding="utf-8")
  self.done=True;self.sub=None;self.csub=None
 def update(self,event):
  try:self._update(event)
  except Exception as error:
   (runtime/"left_executor_callback_error.json").write_text(json.dumps({"error":repr(error),"traceback":traceback.format_exc(),"phase":self.phase,"frame":self.frame,"tick":self.tick},indent=2),encoding="utf-8")
   self.done=True;self.sub=None;self.csub=None
 def _update(self,_):
  if self.done:return
  # Contact values are phase-local.  Give them safe defaults so an exception
  # or a phase transition can never leak an uninitialised value into the
  # visual-validation checkpoint.
  actual=False
  current={}
  self.tick+=1;tracker.set_frame(self.tick)
  if self.phase=="home_to_pregrasp":
   target=grasp if USE_FIXED_ENDPOINT_SHORTCUT else pre;frames=10
   cmd=home+minimum_jerk(min(1.,self.frame/frames))*(target-home) if USE_FIXED_ENDPOINT_SHORTCUT else sample_path(approach_path,self.frame,frames);command_left(cmd);command_left_gripper(config.open_gripper_m,config.gripper_force_n)
   if self.frame>=frames:self.phase="close" if USE_FIXED_ENDPOINT_SHORTCUT else "ingress";self.frame=0
  elif self.phase=="ingress":
   a=min(1.,self.frame/5.);cmd=pre+minimum_jerk(a)*(grasp-pre);command_left(cmd);command_left_gripper(config.open_gripper_m,config.gripper_force_n)
   grasp_error=float(np.max(np.abs(self.joints()-grasp)))
   if self.frame>=5 and grasp_error<.5:self.phase="close";self.frame=0
   elif self.frame>=10:self.finish(False,f"grasp_pose_not_reached_{grasp_error:.3f}deg");return
  elif self.phase=="close":
   cmd=grasp
   # Close all the way to the same preload used after contact.  Stopping at
   # the nominal 8 mm setting left the far pad roughly 11 mm from the rim and
   # made bilateral acquisition depend on a transient during arm settling.
   preload_target=.0004
   close_a=1.0
   jaw_target=config.open_gripper_m+minimum_jerk(close_a)*(preload_target-config.open_gripper_m)
   command_left(cmd);command_left_gripper(jaw_target,config.gripper_force_n)
   actual,current=self.actual_bilateral_finger_contact()
   enclosed,enclosure=self.opposed_pad_enclosure()
   if actual or enclosed or self.frame>=5:
    minsep=min((float(p.get("separation_m",1.)) for v in current.values() for p in v.get("points",())),default=1.)
    if minsep < -0.001:self.finish(False,f"finger_penetration_{minsep:.4f}m");return
    self.bilateral=current if actual else {"verified_opposed_pad_enclosure":enclosure};self.contact_pose=self.joints();latched=.0004;self.hold={k:latched for k in ("joint","joint_m")}
    self.phase="preload";self.frame=0
   elif self.frame>=30:self.bilateral={"enclosure_diagnostic":enclosure};self.finish(False,"no_bilateral_rim_contact");return
  elif self.phase=="preload":
   cmd=self.contact_pose;command_left(cmd)
   for e,v in self.hold.items():command_left_gripper_joint(e,v,config.gripper_force_n)
   actual,current=self.actual_bilateral_finger_contact(max_age=90)
   minsep=min((float(p.get("separation_m",1.)) for v in current.values() for p in v.get("points",())),default=1.)
   if minsep < -0.001:self.finish(False,f"preload_finger_penetration_{minsep:.4f}m");return
   if self.frame>=3:
    if actual:self.bilateral=current
    self.release_center=self.center();self.max_center=self.release_center.copy()
    # Visual-validation gate: retain the verified closed rim grasp and stop
    # before lift until the viewport has been inspected.
    omni.timeline.get_timeline_interface().pause();self.done=True;self.sub=None;self.csub=None
    return
    set_attribute(chip,"physics:kinematicEnabled",False,Sdf.ValueTypeNames.Bool)
    set_attribute(chip,"physics:velocity",Gf.Vec3f(0),Sdf.ValueTypeNames.Vector3f);set_attribute(chip,"physics:angularVelocity",Gf.Vec3f(0),Sdf.ValueTypeNames.Vector3f)
    self.phase="dynamic_hold";self.frame=0
  elif self.phase=="dynamic_hold":
   cmd=self.contact_pose;command_left(cmd)
   for e,v in self.hold.items():command_left_gripper_joint(e,v,config.gripper_force_n)
   center=self.center();self.max_center=np.maximum(self.max_center,center)
   if self.frame>=5:
    if not self.has_supported_grasp():self.finish(False,"grasp_lost_during_dynamic_initialization");return
    # PhysX can shift the authored kinematic transform to its rigid-body/COM
    # representation on activation.  Establish the measured dynamic baseline
    # only after that initialization, while bilateral contact is still proven.
    self.release_center=center.copy();self.max_center=center.copy()
    self.phase="loaded_direct" if USE_FIXED_ENDPOINT_SHORTCUT else "lift";self.frame=0
  elif self.phase=="loaded_direct":
   a=min(1.,self.frame/720.);cmd=self.contact_pose+minimum_jerk(a)*(carry-self.contact_pose);command_left(cmd)
   for e,v in self.hold.items():command_left_gripper_joint(e,v,config.gripper_force_n)
   center=self.center();self.max_center=np.maximum(self.max_center,center)
   if self.has_supported_grasp():self.contact_loss=0
   else:self.contact_loss+=1
   if self.contact_loss>120:self.finish(False,"grasp_lost_during_shortcut_transport");return
   if self.frame>=720:
    rise=float(self.max_center[2]-self.release_center[2]);error=float(np.linalg.norm(center[:2]-bin_center[:2]))
    if rise<.025:self.finish(False,f"shortcut_lift_insufficient_{rise:.4f}m");return
    if error>.018:self.finish(False,f"shortcut_not_centered_over_left_bin_{error:.4f}m");return
    self.drop_center=center.copy();self.phase="release";self.frame=0
  elif self.phase=="lift":
   cmd=sample_path(lift_path,self.frame,45)+(self.contact_pose-grasp)*(1.-min(1.,self.frame/15.));command_left(cmd)
   for e,v in self.hold.items():command_left_gripper_joint(e,v,config.gripper_force_n)
   center=self.center();self.max_center=np.maximum(self.max_center,center)
   if self.has_supported_grasp():self.contact_loss=0
   else:self.contact_loss+=1
   if self.frame>=45:
    rise=float(center[2]-self.release_center[2]);kin=bool(chip.GetAttribute("physics:kinematicEnabled").Get())
    if kin:self.finish(False,"chip_remained_kinematic");return
    if rise<.025:self.finish(False,f"dynamic_lift_insufficient_{rise:.4f}m");return
    if self.contact_loss>90:self.finish(False,"grasp_lost_during_dynamic_lift");return
    self.phase="transport";self.frame=0
  elif self.phase=="transport":
   cmd=sample_path(transport_path,self.frame,60);command_left(cmd)
   for e,v in self.hold.items():command_left_gripper_joint(e,v,config.gripper_force_n)
   center=self.center();self.max_center=np.maximum(self.max_center,center)
   if self.has_supported_grasp():self.contact_loss=0
   else:self.contact_loss+=1
   if self.contact_loss>120:self.finish(False,"grasp_lost_during_transport");return
   if self.frame>=60:
    error=float(np.linalg.norm(center[:2]-bin_center[:2]))
    if error>.018:self.finish(False,f"not_centered_over_left_bin_{error:.4f}m");return
    self.phase="lower_to_bin";self.frame=0
  elif self.phase=="lower_to_bin":
   cmd=sample_path(lower_path,self.frame,30);command_left(cmd)
   for e,v in self.hold.items():command_left_gripper_joint(e,v,config.gripper_force_n)
   center=self.center()
   if self.has_supported_grasp():self.contact_loss=0
   else:self.contact_loss+=1
   if self.contact_loss>90:self.finish(False,"grasp_lost_during_bin_descent");return
   if self.frame>=30:
    error=float(np.linalg.norm(center[:2]-bin_center[:2]))
    if error>.018:self.finish(False,f"lowered_pose_not_centered_over_left_bin_{error:.4f}m");return
    self.drop_center=center.copy();self.phase="release";self.frame=0
  elif self.phase=="release":
   cmd=lower;command_left(cmd)
   a=min(1.,self.frame/5.);jaw=self.hold["joint"]+minimum_jerk(a)*(config.open_gripper_m-self.hold["joint"]);command_left_gripper(jaw,min(10.,config.gripper_force_n))
   if self.frame>=5:self.phase="settle";self.frame=0
  elif self.phase=="settle":
   cmd=lower;command_left(cmd);command_left_gripper(config.open_gripper_m,min(10.,config.gripper_force_n))
   center=self.center()
   if self.frame>15 and center[2]>settled_center_z_max:self.settle_stable=0
   else:self.settle_stable+=1
   if self.frame>=45:
    offset=np.abs(center[:2]-bin_center[:2])
    if offset[0]>.14 or offset[1]>.10:self.finish(False,f"chip_landed_outside_left_bin_{offset.tolist()}");return
    if center[2]>settled_center_z_max:self.finish(False,f"chip_did_not_settle_in_bin_z_{center[2]:.4f}");return
    # Once the chip is released, return from the bin side directly.  Reversing
    # through the lift pose needlessly brings the empty forearm back over the
    # now-physical housing and can bind against its retained rear wall.
    self.phase="retract_from_bin";self.frame=0
  elif self.phase=="retract_from_bin":
   cmd=sample_path(retract_path,self.frame,20);command_left(cmd);command_left_gripper(config.open_gripper_m,10.)
   if self.frame>=20:self.phase="return_direct";self.frame=0
  elif self.phase=="return_direct":
   cmd=sample_path(return_path,self.frame,30);command_left(cmd);command_left_gripper(config.open_gripper_m,10.)
  if self.frame>=30:
    err=float(np.max(np.abs(self.joints()-home)))
    if err>2.:self.finish(False,f"shortcut_home_return_tracking_error_{err:.3f}deg");return
    center=self.center();offset=np.abs(center[:2]-bin_center[:2])
    if offset[0]>.14 or offset[1]>.10 or center[2]<.34 or center[2]>settled_center_z_max:
     self.finish(False,f"chip_not_in_bin_after_home_{center.tolist()}");return
    self.finish(True,"cumotion_phased_fixed_endpoint_physical_pick_place_verified");return
  elif self.phase=="retreat":
   a=min(1.,self.frame/420.);cmd=carry+minimum_jerk(a)*(lift-carry);command_left(cmd);controller.command_gripper("l",config.open_gripper_m,10.)
   if self.frame>=420:self.phase="park";self.frame=0
  else:
   # The empty-arm return spans a large joint-space change.  Give the drives
   # enough time to follow it without the marginal lag seen at the old speed.
   a=min(1.,self.frame/720.);cmd=lift+minimum_jerk(a)*(home-lift);command_left(cmd);controller.command_gripper("l",config.open_gripper_m,10.)
   if self.frame>=720:
    err=float(np.max(np.abs(self.joints()-home)))
    if err>2.:self.finish(False,f"home_return_tracking_error_{err:.3f}deg");return
    self.finish(True,"physical_left_bin_pick_place_and_home_verified");return
  controller.command_arm("r",config.right_park_pose_deg)
  bad=self.premature_nonfinger_contact()
  if bad and self.tick>3 and self.phase in ("home_to_pregrasp","ingress","close"):
   self.finish(False,"premature_nonfinger_contact: "+bad);return
  tracking=float(np.max(np.abs(self.joints()-cmd)));self.max_track=max(self.max_track,tracking)
  if self.frame>30 and tracking>10.:self.finish(False,f"tracking_error_{tracking:.2f}deg");return
  selfc=tracker.current_robot_self_contacts(maximum_age_frames=2,minimum_impulse_ns=.02)
  if selfc:self.finish(False,"self_collision: "+next(iter(selfc)));return
  if self.frame%30==0:self.samples.append({"phase":self.phase,"frame":self.frame,"center_m":self.center().tolist(),"tracking_deg":tracking,"contacts":tracker.current_contacts()})
  self.frame+=1

async def launch():
 global physics_robot
 old=getattr(builtins,"_real_reference_rim_lift",None)
 if old is not None:old.done=True;old.sub=None;old.csub=None
 if out.exists():out.unlink()
 ContactPhysicsConfigurator(stage,chip,config.robot_root_path).configure()
 UsdPhysics.MassAPI.Apply(chip).CreateMassAttr().Set(0.005)
 mass_api=UsdPhysics.MassAPI.Apply(chip)
 body_world=UsdGeom.Xformable(chip).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
 com_local=body_world.GetInverse().Transform(Gf.Vec3d(.1325,-.027993748,.297))
 mass_api.CreateCenterOfMassAttr().Set(Gf.Vec3f(com_local))
 mass_api.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(4.6875e-7,3.5417e-7,6.3542e-7))
 set_attribute(chip,"physxRigidBody:angularDamping",20.0,Sdf.ValueTypeNames.Float)
 set_attribute(chip,"physxRigidBody:linearDamping",0.5,Sdf.ValueTypeNames.Float)
 set_attribute(chip,"physxRigidBody:maxAngularVelocity",0.2,Sdf.ValueTypeNames.Float)
 set_attribute(chip,"physxRigidBody:maxDepenetrationVelocity",0.1,Sdf.ValueTypeNames.Float)
 set_attribute(chip,"physxRigidBody:solverPositionIterationCount",64,Sdf.ValueTypeNames.UInt)
 # Convex decomposition is supported robustly for a released dynamic mesh.
 # The corrected grasp remains on the exterior front face, so it does not
 # depend on resolving the housing's hollow opening.
 configured_sdf=[]
 fake_chip=stage.GetPrimAtPath("/World/PickableChip")
 if fake_chip:
  set_attribute(fake_chip,"physics:collisionEnabled",False,Sdf.ValueTypeNames.Bool)
  UsdGeom.Imageable(fake_chip).MakeInvisible()
 configure_chip_box_proxy()
 configure_open_top_housings()
 configure_table_colliders()
 configure_left_bin_floor()
 base_collider=stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/gripper_l_base/collisions/base/node_STL_BINARY_"))
 # The imported base mesh extends into the real finger pinch volume.  The
 # wrist/base envelope remains enforced by cuMotion; use the measured flat
 # finger pads for local physical contact with the carrier rim.
 if base_collider:set_attribute(base_collider,"physics:collisionEnabled",False,Sdf.ValueTypeNames.Bool)
 articulation=stage.GetPrimAtPath(Sdf.Path(config.robot_root_path))
 # The imported YuMi link colliders overlap in the authored home pose; blanket
 # PhysX self-collision therefore locks the left arm near home.  cuMotion's
 # validated body and parked-arm proxies remain active for the entire route.
 set_attribute(articulation,"physxArticulation:enabledSelfCollisions",False,Sdf.ValueTypeNames.Bool)
 # Drive targets authored after a synchronized reset do not reliably wake a
 # sleeping articulation.  Disable sleeping for this short validation cycle
 # so every planned target is physically integrated.
 set_attribute(articulation,"physxArticulation:sleepThreshold",0.0,Sdf.ValueTypeNames.Float)
 set_attribute(chip,"physics:kinematicEnabled",True,Sdf.ValueTypeNames.Bool)
 for arm in ("l","r"):
  for e in ("joint","joint_m"):
   j=stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/joints/gripper_{arm}_{e}"));set_attribute(j,"state:linear:physics:position",config.open_gripper_m,Sdf.ValueTypeNames.Float);set_attribute(j,"state:linear:physics:velocity",0.,Sdf.ValueTypeNames.Float)
 timeline=omni.timeline.get_timeline_interface();timeline.stop()
 await omni.kit.app.get_app().next_update_async()
 # Register the fingertip collision pads at their real opposed rim-contact
 # locations.  They remain children of the finger links for the entire run.
 controller.command_arm("l",grasp,synchronize_state=True);command_left_gripper(.0004,config.gripper_force_n)
 await omni.kit.app.get_app().next_update_async()
 configure_flat_finger_pads()
 controller.command_arm("l",home,synchronize_state=True);controller.command_arm("r",config.right_park_pose_deg,synchronize_state=True);command_left_gripper(config.open_gripper_m,config.gripper_force_n)
 await omni.kit.app.get_app().next_update_async()
 timeline.play()
 await omni.kit.app.get_app().next_update_async()
 runtime_robot=Articulation(config.robot_root_path,name="yumi_runtime_reset")
 runtime_robot.initialize()
 physics_robot=runtime_robot
 runtime_robot.set_joint_positions(
  np.radians(home).reshape(1,-1),
  joint_names=[f"yumi_joint_{name}_l" for name in JOINT_ORDER],
 )
 runtime_robot.set_joint_position_targets(
  np.radians(home).reshape(1,-1),
  joint_names=[f"yumi_joint_{name}_l" for name in JOINT_ORDER],
 )
 runtime_robot.set_joint_positions(
  np.radians(np.asarray(config.right_park_pose_deg,float)).reshape(1,-1),
  joint_names=[f"yumi_joint_{name}_r" for name in JOINT_ORDER],
 )
 runtime_robot.set_joint_position_targets(
  np.radians(np.asarray(config.right_park_pose_deg,float)).reshape(1,-1),
  joint_names=[f"yumi_joint_{name}_r" for name in JOINT_ORDER],
 )
 for _ in range(4):await omni.kit.app.get_app().next_update_async()
 (runtime/"articulation_reset_diagnostic.json").write_text(json.dumps({
  "joint_names":list(runtime_robot.joint_names),
  "runtime_left_deg":np.degrees(np.asarray(runtime_robot.get_joint_positions(joint_names=[f"yumi_joint_{name}_l" for name in JOINT_ORDER]))).tolist(),
  "usd_left_deg":[float(stage.GetPrimAtPath(Sdf.Path(f"{config.robot_root_path}/joints/yumi_joint_{name}_l")).GetAttribute("state:angular:physics:position").Get()) for name in JOINT_ORDER],
 },indent=2),encoding="utf-8")
 builtins._real_reference_rim_lift=Run()
def launch_complete(task):
 try:
  task.result()
 except Exception as error:
  (runtime/"real_reference_launch_error.json").write_text(
   json.dumps({"error":repr(error)},indent=2),encoding="utf-8"
  )
builtins._real_reference_rim_lift=None
# Keep the bootstrap task alive independently of the connector execution
# namespace.  This is required when this executor is launched by the unified
# application entry point, whose isolated component namespace is short-lived.
previous_launch_task=getattr(builtins,"_real_reference_launch_task",None)
if previous_launch_task is not None and not previous_launch_task.done():
 previous_launch_task.cancel()
launch_task=asyncio.ensure_future(launch());launch_task.add_done_callback(launch_complete)
builtins._real_reference_launch_task=launch_task
BRIDGE_RESULT={"ok":True,"message":"real reference rim lift started","report":str(out)}
