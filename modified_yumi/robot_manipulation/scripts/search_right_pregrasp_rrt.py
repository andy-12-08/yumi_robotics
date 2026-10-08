"""Resume a bounded bidirectional RRT batch without blocking Isaac's UI."""
import json, sys
from pathlib import Path
import xml.etree.ElementTree as ET
import cumotion
import numpy as np

HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path: sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend
from cumotion_pipeline.world import PlanningWorldFactory

P=HERE.parent; REPO=P.parents[1]; INITIAL=REPO/"initial_yumi/pick_place_single_arm/.runtime"
OUT=P/".runtime/right_pregrasp_rrt_progress.json"
settings=json.loads((P/"config/right_cumotion_pipeline.json").read_text()); settings["max_graph_iterations"]=20
task=load_config(P/"config/bimanual_pick_place.json")
backend=CumotionBackend(RobotAssetFactory(REPO,P/".runtime",settings).build("empty"),PlanningWorldFactory(active_stage(),task,settings),settings)
backend.world.world_view.update(); inspector=cumotion.create_robot_world_inspector(backend.robot.robot_description,backend.world.world_view)
root=ET.parse(INITIAL/"cumotion_yumi_right_arm/robot.urdf").getroot(); by_name={}
for joint in root.findall("joint"):
 limit=joint.find("limit")
 if limit is not None and "lower" in limit.attrib: by_name[joint.attrib["name"]]=(float(limit.attrib["lower"]),float(limit.attrib["upper"]))
limits=np.asarray([by_name[f"yumi_joint_{n}_r"] for n in ("1","2","7","3","4","5","6")])
sol=json.loads((P/".runtime/right_pad_centered_grasp.json").read_text())
val=json.loads((P/".runtime/right_pad_centered_path_validation.json").read_text())
exit_row=json.loads((P/".runtime/right_home_exit_candidates.json").read_text())["candidates"][0]
clearance_exit=json.loads((P/".runtime/right_clearance_exit.json").read_text())
pregrasp_clearance=json.loads((P/".runtime/right_pregrasp_clearance.json").read_text())
goal_ids=[r["candidate_index"] for r in val["candidate_results"] if r.get("ingress_valid")]
start=np.radians(clearance_exit["samples_deg"][-1])

if OUT.exists(): state=json.loads(OUT.read_text())
else: state={"goal_cursor":0,"iteration":0,"solutions":[],"attempts":[]}
goal_id=goal_ids[min(int(state["goal_cursor"]),len(goal_ids)-1)]
goal_corridor=next(r for r in pregrasp_clearance["results"] if r["candidate_index"]==goal_id)["samples_deg"]
goal=np.radians(goal_corridor[-1])
if state.get("active_goal")!=goal_id:
 state.update({"active_goal":goal_id,"iteration":0,"a":[start.tolist()],"ap":[-1],"b":[goal.tolist()],"bp":[-1],"swapped":False})
a=[np.asarray(q,float) for q in state["a"]];ap=list(state["ap"]);b=[np.asarray(q,float) for q in state["b"]];bp=list(state["bp"]);swapped=bool(state["swapped"])
cache={}
def valid(q):
 key=tuple(np.round(q,5))
 if key not in cache: cache[key]=not inspector.in_collision_with_obstacle(q) and not inspector.in_self_collision(q)
 return cache[key]
def edge(x,y,res=.03):
 n=max(2,int(np.ceil(np.linalg.norm(y-x)/res))+1)
 return all(valid(x+t*(y-x)) for t in np.linspace(0,1,n)[1:])
def nearest(nodes,q):return int(np.argmin([np.linalg.norm(v-q) for v in nodes]))
def extend(nodes,parents,target,step=.09):
 i=nearest(nodes,target);d=target-nodes[i];n=np.linalg.norm(d);q=target.copy() if n<=step else nodes[i]+d*step/n;q=np.clip(q,limits[:,0],limits[:,1])
 if not valid(q) or not edge(nodes[i],q):return None
 nodes.append(q);parents.append(i);return len(nodes)-1
def trace(nodes,parents,i):
 out=[]
 while i>=0:out.append(nodes[i]);i=parents[i]
 return out[::-1]

batch=600; base_iteration=int(state["iteration"]);rng=np.random.default_rng(9252026+base_iteration);result=None
for local in range(batch):
 iteration=base_iteration+local;r=rng.random()
 if r<.20:sample=goal if not swapped else start
 elif r<.78:
  alpha=rng.random();center=start+alpha*(goal-start);sample=np.clip(center+rng.normal(0,(.40,.35,.45,.40,.80,.50,.80),7),limits[:,0],limits[:,1])
 else:sample=rng.uniform(limits[:,0],limits[:,1])
 ia=extend(a,ap,sample)
 if ia is not None:
  ib=nearest(b,a[ia])
  if np.linalg.norm(b[ib]-a[ia])<.20 and edge(b[ib],a[ia]):
   left=trace(a,ap,ia);right=trace(b,bp,ib);path=left+right[::-1] if not swapped else right+left[::-1]
   if np.linalg.norm(path[0]-start)>1e-5:path=path[::-1]
   prefix=np.radians(clearance_exit["samples_deg"]);suffix=np.radians(goal_corridor[::-1])
   cost=float(exit_row["cost_rad"])+sum(np.linalg.norm(prefix[i+1]-prefix[i]) for i in range(len(prefix)-1))+sum(np.linalg.norm(path[i+1]-path[i]) for i in range(len(path)-1))+sum(np.linalg.norm(suffix[i+1]-suffix[i]) for i in range(len(suffix)-1))
   result={"candidate_index":goal_id,"iterations":iteration+1,"cost_rad":cost,"samples_deg":clearance_exit["samples_deg"]+np.degrees(path[1:]).tolist()+goal_corridor[-2::-1]};break
 a,b=b,a;ap,bp=bp,ap;swapped=not swapped
state["iteration"]=base_iteration+(local+1);state.update({"a":[q.tolist() for q in a],"ap":ap,"b":[q.tolist() for q in b],"bp":bp,"swapped":swapped})
if result:
 state["solutions"].append(result);state["goal_cursor"]+=1;state["active_goal"]=None
elif state["iteration"]>=12000:
 state["attempts"].append({"candidate_index":goal_id,"iterations":state["iteration"],"found":False});state["goal_cursor"]+=1;state["active_goal"]=None
state["complete"]=state["goal_cursor"]>=len(goal_ids);state["passed"]=bool(state["solutions"])
OUT.write_text(json.dumps(state,indent=2))
CONNECTOR_RESULT={"accepted":True,"passed":state["passed"],"complete":state["complete"],"goal":goal_id,"iteration":state["iteration"],"tree_nodes":len(a)+len(b),"validity_queries":len(cache),"found":result is not None}
