"""Refine the coarse adaptive pickup frontier to 5 mm resolution."""
import asyncio,builtins,json,math
from pathlib import Path
import omni.kit.app,omni.timeline
ROOT=Path(__file__).resolve().parents[1]; COARSE=ROOT/"pickup_reachability_dense_5mm.json"; OUT=ROOT/"pickup_reachability_adaptive_5mm.json"
controller_path=ROOT/"scripts/final_autonomous_pick_place.py";ns={"__file__":str(controller_path),"__name__":"__adaptive_refine__"}
exec(compile(controller_path.read_text(encoding="utf-8"),str(controller_path),"exec"),ns)
def hull(points):
 p=sorted(set(map(tuple,points)))
 def cross(o,a,b):return(a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
 lo=[]
 for x in p:
  while len(lo)>=2 and cross(lo[-2],lo[-1],x)<=0:lo.pop()
  lo.append(x)
 up=[]
 for x in reversed(p):
  while len(up)>=2 and cross(up[-2],up[-1],x)<=0:up.pop()
  up.append(x)
 return [list(x) for x in lo[:-1]+up[:-1]]
async def run():
 omni.timeline.get_timeline_interface().stop();app=omni.kit.app.get_app()
 for _ in range(5):await app.next_update_async()
 coarse=json.loads(COARSE.read_text(encoding="utf-8"));good={tuple(x["xy_m"]) for x in coarse["feasible"]};bad={tuple(x["xy_m"]) for x in coarse["rejected"]}
 candidates=[]
 for xi in range(41):
  x=round(.250+.005*xi,3)
  for yi in range(53):
   y=round(-.300+.005*yi,3)
   if (x,y) in good or (x,y) in bad:continue
   near_good=any(math.hypot(x-a,y-b)<=.012 for a,b in good);near_bad=any(math.hypot(x-a,y-b)<=.012 for a,b in bad)
   if near_good and near_bad:candidates.append((x,y))
 z=float(ns["GROUND_CUBE_Z"]);ref_good=[];ref_bad=[]
 for i,(x,y) in enumerate(candidates):
  try:
   approach=ns["_solve_dls_tcp_pose_once"]([x,y,z+ns["MIN_VERTICAL_CLEARANCE_M"]],ns["LIFT_GRIPPER_BASE_ROT"],ns["RIGHT_READY"],"refine_approach")
   for label,rot,tilt,az in ns["adaptive_pick_rotations"]():
    if tilt>2:continue
    try:
     pick=ns["_solve_dls_tcp_pose_once"]([x,y,z],rot,approach["pose"],f"refine_pick_{label}");lift=ns["_solve_dls_tcp_pose_once"]([x,y,z+ns["MIN_VERTICAL_CLEARANCE_M"]],rot,pick["pose"],f"refine_lift_{label}");break
    except Exception:pass
   else:raise RuntimeError("no upright/2deg solution")
   seg=[("ready_approach",ns["RIGHT_READY"],approach["pose"]),("approach_pick",approach["pose"],pick["pose"]),("pick_lift",pick["pose"],lift["pose"])]
   tcp=ns["collision_preflight_joint_plan"](seg);links=ns["link_collision_preflight_joint_plan"](seg)
   if not tcp.allowed or not links.allowed:raise RuntimeError("collision")
   ref_good.append({"xy_m":[x,y],"orientation_label":label,"tilt_deg":tilt,"tilt_azimuth_deg":az})
  except Exception as exc:ref_bad.append({"xy_m":[x,y],"reason":str(exc)[:500]})
  if i%3==0:await app.next_update_async()
 all_good=[x["xy_m"] for x in coarse["feasible"]]+[x["xy_m"] for x in ref_good]
 OUT.write_text(json.dumps({"complete":True,"coarse_grid_m":.01,"refined_grid_m":.005,"refined_candidates":len(candidates),"refined_feasible":ref_good,"refined_rejected":ref_bad,"all_feasible_xy_m":all_good,"convex_hull_xy_m":hull(all_good)},indent=2),encoding="utf-8")
builtins._yumi_refine_pickup_task=asyncio.ensure_future(run())
