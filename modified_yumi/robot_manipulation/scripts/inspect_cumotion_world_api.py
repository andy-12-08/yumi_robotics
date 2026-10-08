import inspect,json
from pathlib import Path
from isaacsim.robot_motion.cumotion import CumotionWorldInterface,GraphBasedMotionPlanner
def describe(obj):
 out={"signature":str(inspect.signature(obj)),"doc":inspect.getdoc(obj)}
 try:out["source"]=inspect.getsource(obj)
 except Exception as exc:out["source_error"]=repr(exc)
 return out
data={"world_init":describe(CumotionWorldInterface),"add_cubes":describe(CumotionWorldInterface.add_cubes),"graph_plan":describe(GraphBasedMotionPlanner.plan_to_cspace_target)}
path=Path(__file__).resolve().parents[1]/".runtime/cumotion_world_api.json";path.write_text(json.dumps(data,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),"world_signature":data["world_init"]["signature"],"world_doc":data["world_init"]["doc"],"add_cubes_doc":data["add_cubes"]["doc"],"graph_doc":data["graph_plan"]["doc"]}
