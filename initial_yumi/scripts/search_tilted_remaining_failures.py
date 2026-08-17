"""Search centred tilted grasps for former failure cases 2 through 5."""
import asyncio, builtins, json, math
from pathlib import Path
import numpy as np
import omni.kit.app, omni.timeline

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tilted_remaining_failures_search.json"
CASES = {
    "02_outside_far_left": [0.280, -0.200],
    "03_outside_top": [0.370, -0.095],
    "04_outside_far_right": [0.430, -0.185],
    "05_outside_upper_left": [0.340, -0.105],
}
controller_path = ROOT / "scripts/final_autonomous_pick_place.py"
ns = {"__file__": str(controller_path), "__name__": "__tilted_remaining_search__"}
exec(compile(controller_path.read_text(encoding="utf-8"), str(controller_path), "exec"), ns)

def axis_angle(axis, angle):
    a=np.asarray(axis,dtype=float); a/=np.linalg.norm(a); x,y,z=a
    c,s,t=math.cos(angle),math.sin(angle),1-math.cos(angle)
    return np.array([[t*x*x+c,t*x*y-s*z,t*x*z+s*y],[t*x*y+s*z,t*y*y+c,t*y*z-s*x],[t*x*z-s*y,t*y*z+s*x,t*z*z+c]])

async def search():
    omni.timeline.get_timeline_interface().stop(); app=omni.kit.app.get_app()
    for _ in range(5): await app.next_update_async()
    report={}; total=0; base=np.asarray(ns["PICK_GRIPPER_BASE_ROT"],dtype=float); z=float(ns["GROUND_CUBE_Z"])
    for label,xy in CASES.items():
        feasible=[]; rejected=[]
        approach=ns["solve_dls_tcp_pose"]([xy[0],xy[1],z+ns["MIN_VERTICAL_CLEARANCE_M"]],ns["LIFT_GRIPPER_BASE_ROT"],ns["RIGHT_READY"],f"{label}_approach")
        for angle in (2,4,6,8,10,12,15):
            for azimuth in range(0,360,45):
                total+=1; az=math.radians(azimuth); axis=[math.cos(az),math.sin(az),0]
                rotation=(axis_angle(axis,math.radians(angle))@base).tolist()
                try:
                    contact=ns["solve_dls_tcp_pose"]([xy[0],xy[1],z],rotation,approach["pose"],f"{label}_{angle}_{azimuth}_contact")
                    lift=ns["solve_dls_tcp_pose"]([xy[0],xy[1],z+ns["MIN_VERTICAL_CLEARANCE_M"]],rotation,contact["pose"],f"{label}_{angle}_{azimuth}_lift")
                    seg=[("ready_approach",ns["RIGHT_READY"],approach["pose"]),("approach_contact",approach["pose"],contact["pose"]),("contact_lift",contact["pose"],lift["pose"])]
                    tcp=ns["collision_preflight_joint_plan"](seg); links=ns["link_collision_preflight_joint_plan"](seg)
                    if not tcp.allowed or not links.allowed: raise RuntimeError(f"collision:{tcp.reason}/{links.reason}")
                    feasible.append({"angle_deg":angle,"azimuth_deg":azimuth,"rotation":rotation,"contact_error_m":contact["position_error_m"],"lift_error_m":lift["position_error_m"],"contact_orientation_error_rad":contact["orientation_error_rad"]})
                except Exception as exc: rejected.append({"angle_deg":angle,"azimuth_deg":azimuth,"reason":str(exc)[:800]})
                report[label]={"xy_m":xy,"feasible":feasible,"rejected":rejected}
                OUT.write_text(json.dumps({"complete":False,"tested":total,"cases":report},indent=2),encoding="utf-8")
                await app.next_update_async()
        feasible.sort(key=lambda x:(x["angle_deg"],x["contact_error_m"]+x["lift_error_m"]))
        report[label]={"xy_m":xy,"feasible_count":len(feasible),"best":feasible[0] if feasible else None,"feasible":feasible,"rejected":rejected}
    OUT.write_text(json.dumps({"complete":True,"tested":total,"cases":report},indent=2),encoding="utf-8")

builtins._yumi_tilted_remaining_task=asyncio.ensure_future(search())
