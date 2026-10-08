"""Bounded bidirectional local search from extracted right grasp to transport."""
import importlib, json, sys
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

S=Path(__file__).resolve().parent
if str(S) not in sys.path: sys.path.insert(0,str(S))
for name in tuple(sys.modules):
    if name=="cumotion_pipeline" or name.startswith("cumotion_pipeline."): del sys.modules[name]
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory

P=S.parent; REPO=P.parents[1]; INITIAL=REPO/"initial_yumi/pick_place_single_arm/.runtime"
settings=json.loads((P/"config/right_cumotion_pipeline.json").read_text()); settings["max_graph_iterations"]=50
task=load_config(P/"config/bimanual_pick_place.json")
ik=json.loads((P/".runtime/right_task_endpoints.json").read_text())
clear=json.loads((P/".runtime/right_loaded_clearance_search.json").read_text())
backend=CumotionBackend(RobotAssetFactory(REPO,P/".runtime",settings).build("loaded"),PlanningWorldFactory(active_stage(),task,settings),settings)

root=ET.parse(INITIAL/"cumotion_yumi_right_arm/robot.urdf").getroot(); by_name={}
for joint in root.findall("joint"):
    limit=joint.find("limit")
    if limit is not None and "lower" in limit.attrib: by_name[joint.attrib["name"]]=(float(limit.attrib["lower"]),float(limit.attrib["upper"]))
limits=np.asarray([by_name[f"yumi_joint_{n}_r"] for n in ("1","2","7","3","4","5","6")])
start=np.radians(clear["tested"][0]["poses_deg"][-1]); tiny=np.asarray((1e-4,0,0,0,0,0,0))
goals=[("transport",13,ik["candidate_summaries"]["transport_clear"][13]["pose_deg"])]
rng=np.random.default_rng(9242037); cache={}

def valid(q):
    key=tuple(np.round(q,5))
    if key not in cache: cache[key]=backend.graph.plan_to_cspace_target(q,q+tiny) is not None
    return cache[key]

def edge(a,b,resolution=.035):
    count=max(2,int(np.ceil(np.linalg.norm(b-a)/resolution))+1)
    return all(valid(a+t*(b-a)) for t in np.linspace(0,1,count)[1:])

def nearest(nodes,q): return int(np.argmin([np.linalg.norm(v-q) for v in nodes]))

def extend(nodes,parents,target,step=.10):
    i=nearest(nodes,target); delta=target-nodes[i]; distance=np.linalg.norm(delta)
    q=target.copy() if distance<=step else nodes[i]+step*delta/distance
    q=np.clip(q,limits[:,0],limits[:,1])
    if not valid(q) or not edge(nodes[i],q): return None
    nodes.append(q); parents.append(i); return len(nodes)-1

def trace(nodes,parents,index):
    result=[]
    while index>=0: result.append(nodes[index]); index=parents[index]
    return result[::-1]

attempts=[]; solution=None
for goal_kind,goal_index,goal_pose in goals:
    goal=np.radians(goal_pose)
    if not valid(goal): continue
    a=[start.copy()]; ap=[-1]; b=[goal.copy()]; bp=[-1]
    swapped=False
    for iteration in range(1200):
        alpha=rng.random()
        center=start+alpha*(goal-start)
        sigma=(.06,.12,.24,.45)[(iteration//300)%4]
        sample=np.clip(center+rng.normal(0,sigma,7),limits[:,0],limits[:,1]) if rng.random()<.9 else rng.uniform(limits[:,0],limits[:,1])
        ia=extend(a,ap,sample)
        if ia is not None:
            ib=nearest(b,a[ia])
            if np.linalg.norm(b[ib]-a[ia])<.18 and edge(b[ib],a[ia]):
                left=trace(a,ap,ia); right=trace(b,bp,ib)
                path=left+right[::-1] if not swapped else right+left[::-1]
                if np.linalg.norm(path[0]-start)>1e-5: path=path[::-1]
                solution={"goal_kind":goal_kind,"goal_index":goal_index,"iterations":iteration+1,"samples_deg":np.degrees(path).tolist(),
                          "cost_rad":float(sum(np.linalg.norm(path[i+1]-path[i]) for i in range(len(path)-1)))}
                break
        a,b=b,a; ap,bp=bp,ap; swapped=not swapped
    attempts.append({"goal_kind":goal_kind,"goal_index":goal_index,"nodes":len(a)+len(b),"found":solution is not None})
    if solution: break

out={"passed":solution is not None,"solution":solution,"attempts":attempts,"validity_queries":len(cache)}
(P/".runtime/right_loaded_local_rrt.json").write_text(json.dumps(out,indent=2))
CONNECTOR_RESULT={"accepted":True,"passed":out["passed"],"attempts":attempts,"validity_queries":len(cache),
                  "solution":None if solution is None else {k:v for k,v in solution.items() if k!="samples_deg"}}
