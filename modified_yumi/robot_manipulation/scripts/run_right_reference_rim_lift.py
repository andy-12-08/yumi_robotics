"""Run the verified physical executor with its right-arm task profile.

The physical state machine remains single-sourced in the left/reference
executor.  This adapter replaces only the task-profile bootstrap and the
arm-specific USD/controller identifiers before executing that state machine.
"""

from pathlib import Path


project = Path(__file__).resolve().parents[1]
source_path = project / "scripts/run_real_reference_rim_lift.py"
source = source_path.read_text(encoding="utf-8")

start = source.index("project=Path(__file__).resolve().parents[1]")
stop = source.index("USE_FIXED_ENDPOINT_SHORTCUT=False") + len("USE_FIXED_ENDPOINT_SHORTCUT=False")
bootstrap = '''project=Path(__file__).resolve().parents[1]; runtime=project/".runtime"
import importlib, bimanual.contacts as _contacts_module, bimanual.physics as _physics_module, bimanual.runtime as _runtime_module
_contacts_module=importlib.reload(_contacts_module);PhysicalContactTracker=_contacts_module.PhysicalContactTracker
_physics_module=importlib.reload(_physics_module);ContactPhysicsConfigurator=_physics_module.ContactPhysicsConfigurator;ContactPhysicsSettings=_physics_module.ContactPhysicsSettings
_runtime_module=importlib.reload(_runtime_module);active_stage=_runtime_module.active_stage
config=load_config(project/"config/bimanual_pick_place.json")
_BaseDriveController=DualArmDriveController
class DualArmDriveController(_BaseDriveController):
 def command_gripper(self,suffix,opening_m,maximum_force):
  return super().command_gripper(suffix,opening_m,maximum_force)
right_settings=json.loads((project/"config/right_cumotion_pipeline.json").read_text(encoding="utf-8"))
right_poses=right_settings["fixed_poses_deg"]
pre=np.asarray(right_poses["pregrasp"],float);grasp=np.asarray(right_poses["grasp"],float)
lift=np.asarray(right_poses["lift"],float);carry=np.asarray(right_poses["carry"],float)
lower=np.asarray(right_poses["lowered_drop"],float);home=np.asarray(right_poses["home"],float)
cumotion_plan=json.loads((runtime/"right_cumotion_plan.json").read_text(encoding="utf-8"))
if not cumotion_plan.get("passed"): raise RuntimeError("The right-arm cuMotion plan has not passed validation")
planned={row["name"]:np.asarray(row["samples_deg"],float) for row in cumotion_plan["selected_segments"]}
def planned_path(*names):
 rows=[]
 for name in names:
  part=planned[name];rows.extend(part if not rows else part[1:])
 return np.asarray(rows,float)
def sample_path(path,frame,frames):
 fraction=min(1.,max(0.,frame/float(frames)))
 lengths=np.linalg.norm(np.diff(path,axis=0),axis=1);cumulative=np.r_[0.,np.cumsum(lengths)]
 if cumulative[-1]<=1e-9:return path[-1].copy()
 distance=fraction*cumulative[-1];i=min(len(path)-2,int(np.searchsorted(cumulative,distance,side="right")-1))
 a=(distance-cumulative[i])/max(1e-9,cumulative[i+1]-cumulative[i])
 return path[i]+a*(path[i+1]-path[i])
approach_path=planned_path("leave_joint_limit","home_to_approach_clear")
ingress_path=planned_path("contact_ingress")
clearance=json.loads((runtime/"right_loaded_clearance_search.json").read_text(encoding="utf-8"))
if not clearance.get("passed"):raise RuntimeError("The custom right loaded-clearance search has not passed")
best=clearance["best"];extract=np.vstack((grasp,np.asarray(best["poses_deg"],float)))
cross=np.asarray(best["bridge"]["samples_deg"],float)
lift_path=extract
transport_path=np.vstack((extract[-1],cross[:-12]))
lower_path=np.vstack((transport_path[-1],cross[-12:]))
retract_path=lower_path[::-1].copy()
def join_paths(*parts):
 rows=[]
 for part in parts:rows.extend(part if not rows else part[1:])
 return np.asarray(rows,float)
return_path=join_paths(transport_path[::-1],lift_path[::-1],ingress_path[::-1],approach_path[::-1])
lift=lift_path[-1].copy();carry=transport_path[-1].copy();lower=lower_path[-1].copy()
bin_center=np.asarray((0.3632039537,-0.3240203459,0.4740),float)
USE_FIXED_ENDPOINT_SHORTCUT=False'''
source = source[:start] + bootstrap + source[stop:]

replacements = (
    ("real_reference_rim_lift_result.json", "right_reference_rim_lift_result.json"),
    ("left_cumotion_application_status.json", "right_cumotion_application_status.json"),
    ("configure_left_bin_floor", "configure_right_bin_floor"),
    ("/World/left_bin_physical_floor", "/World/right_bin_physical_floor"),
    ("/World/left_bin_physical_bin", "/World/right_bin_physical_bin"),
    ("gripper_l", "gripper_r"),
    ('yumi_joint_{n}_l', 'yumi_joint_{n}_r'),
    ('command_arm("l"', 'command_arm("r"'),
    ('command_gripper("l"', 'command_gripper("r"'),
    ('command_gripper_joint("l"', 'command_gripper_joint("r"'),
    ("has_opposing_left_grasp()", 'has_opposing_grasp("r")'),
    ("_real_reference_rim_lift", "_right_reference_rim_lift"),
    ("_real_reference_launch_task", "_right_reference_launch_task"),
    ("real_reference_launch_error.json", "right_reference_launch_error.json"),
)
for old, new in replacements:
    source = source.replace(old, new)
source = source.replace(
    'if not tracker.has_opposing_grasp("r"):self.finish(False,"grasp_lost_during_dynamic_initialization");return',
    'if not self.actual_bilateral_finger_contact(max_age=90)[0]:self.finish(False,"grasp_lost_during_dynamic_initialization");return',
)
# Contact-offset proximity is not a load-bearing grasp.  For the right arm,
# require both pads to reach the actual surface (slight negative separation)
# before the state machine latches the jaw targets and enables gravity.
source = source.replace("and minsep<=0.001:", "and minsep<=0.00015:")
source = source.replace(
    "frames=480 if USE_FIXED_ENDPOINT_SHORTCUT else 540",
    "frames=480 if USE_FIXED_ENDPOINT_SHORTCUT else 1800",
)
source = source.replace(
    'a=min(1.,self.frame/180.);cmd=pre+minimum_jerk(a)*(grasp-pre)',
    'cmd=sample_path(ingress_path,self.frame,900)',
)
source = source.replace('if self.frame>=180:self.phase="close"', 'if self.frame>=900:self.phase="close"')
# A long, narrow ingress can temporarily accumulate servo error even when it
# is geometrically clear.  Keep the global 10-degree guard elsewhere, but let
# ingress finish and require the fixed grasp endpoint to settle before close.
source = source.replace(
    'if self.frame>30 and tracking>10.:self.finish(False,f"tracking_error_{tracking:.2f}deg");return',
    'if self.frame>30 and tracking>(30. if self.phase=="ingress" else 10.):self.finish(False,f"tracking_error_{tracking:.2f}deg");return',
)
source = source.replace("self.release_center[2]-.008", "self.release_center[2]-.010")
# The mirrored right jaw reaches contact with almost no stored drive error.
# Apply only a small force-producing preload after first bilateral contact.
# The previous 8 mm override compressed the chip against the housing before
# Retain enough jaw travel for contact as the part clears its pocket, but limit
# the drive force below.  Position-only tuning either slipped or over-clamped.
source = source.replace("jaw_target-.0010", "jaw_target-.0080")
source = source.replace(
    'self.hold={k:latched for k in ("joint","joint_m")}',
    'self.hold={"joint":latched,"joint_m":latched}',
)
source = source.replace('jaw=self.hold["joint"]+', 'jaw=self.hold["joint_m"]+')
# Cap the latched hold force per jaw.  The base executor's 40 N is excessive
# for this component; 8 N preserves normal force without the crushing seen in
# the earlier deep-preload test.
source = source.replace(
    'controller.command_gripper_joint("r",e,v,config.gripper_force_n)',
    'controller.command_gripper_joint("r",e,v,min(config.gripper_force_n,8.0))',
)
# Minimise the time spent squeezing while the chip is still constrained by its
# pocket.  Keep a brief contact settle and dynamic-body initialization, then
# begin the collision-validated extraction trajectory immediately.
source = source.replace(
    'if self.frame>=60:\n    if actual:self.bilateral=current',
    'if self.frame>=20:\n    if actual:self.bilateral=current',
)
source = source.replace(
    'if self.frame>=60:\n    if not self.actual_bilateral_finger_contact(max_age=90)[0]:self.finish(False,"grasp_lost_during_dynamic_initialization");return',
    'if self.frame>=1:\n    if not self.actual_bilateral_finger_contact(max_age=90)[0]:self.finish(False,"grasp_lost_during_dynamic_initialization");return',
)
source = source.replace("Gf.Vec3d(.016,.016,.006)", "Gf.Vec3d(.024,.024,.006)")
# The active proxy represents only the small removable component, not the
# oversized parent CAD mesh.  Give that physical component a realistic mass.
source = source.replace(
    "ContactPhysicsConfigurator(stage,chip,config.robot_root_path).configure()",
    "ContactPhysicsConfigurator(stage,chip,config.robot_root_path,ContactPhysicsSettings(mass_kg=0.010)).configure()",
)
source = source.replace(
    'set_attribute(j,"state:linear:physics:position",config.open_gripper_m,Sdf.ValueTypeNames.Float)',
    'set_attribute(j,"state:linear:physics:position",config.open_gripper_m,Sdf.ValueTypeNames.Float)',
)
source = source.replace(
    "sample_path(transport_path,self.frame,600)",
    "sample_path(transport_path,self.frame,1800)",
)
source = source.replace("if self.frame>=600:", "if self.frame>=1800:")
source = source.replace(
    "sample_path(lift_path,self.frame,420)",
    "sample_path(lift_path,self.frame,1200)",
)
source = source.replace("if self.frame>=420:", "if self.frame>=1200:")
# The replacement above changes the lift duration and would otherwise also
# alter the close-phase failure timeout, since both used 420 in the base file.
source = source.replace(
    'elif self.frame>=1200:self.finish(False,"no_bilateral_rim_contact");return',
    'elif self.frame>=420:self.finish(False,"no_bilateral_rim_contact");return',
)
source = source.replace(
    "sample_path(return_path,self.frame,720)",
    "sample_path(return_path,self.frame,1200)",
)
source = source.replace(
    'if self.frame>=720:\n    err=float(np.max(np.abs(self.joints()-home)))\n    if err>2.:self.finish(False,f"shortcut_home_return_tracking_error_{err:.3f}deg")',
    'if self.frame>=1200:\n    err=float(np.max(np.abs(self.joints()-home)))\n    if err>2.:self.finish(False,f"shortcut_home_return_tracking_error_{err:.3f}deg")',
)
source = source.replace(" def update(self,_):", " def _update_impl(self,_):")
source = source.replace(
    "async def launch():",
    ''' def update(self,event):
  try:return self._update_impl(event)
  except Exception as exc:
   import traceback
   (runtime/"right_executor_callback_error.json").write_text(json.dumps({"phase":self.phase,"frame":self.frame,"error":repr(exc),"traceback":traceback.format_exc()},indent=2),encoding="utf-8")
   self.finish(False,"executor_callback_exception");return

async def launch():''',
)

# The broad active-arm substitutions above also touch the parked-arm command;
# restore that one exact update-loop command to the inactive left arm.
source = source.replace(
    '  controller.command_arm("r",config.right_park_pose_deg)',
    '  controller.command_arm("l",config.left_park_pose_deg)',
)
source = source.replace(
    'controller.command_arm("r",home,synchronize_state=True);controller.command_arm("r",config.right_park_pose_deg,synchronize_state=True)',
    'controller.command_arm("r",home,synchronize_state=True);controller.command_arm("l",config.left_park_pose_deg,synchronize_state=True)',
)

namespace = {"__file__": str(source_path), "__name__": "__right_reference_executor__"}
exec(compile(source, str(source_path), "exec"), namespace, namespace)
CONNECTOR_RESULT = {"accepted": True, "message": "right-arm physical cycle started", "result": str(project / ".runtime/right_reference_rim_lift_result.json")}
