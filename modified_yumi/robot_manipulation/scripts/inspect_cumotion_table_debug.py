import json,sys
from pathlib import Path
import numpy as np,warp as wp
from pxr import Usd,UsdGeom
from isaacsim.robot_motion.cumotion import CumotionWorldInterface
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from bimanual.geometry import bounds_min_max
from cumotion_pipeline.world import PlanningWorldFactory
P=HERE.parent;cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());task=load_config(P/"config/bimanual_pick_place.json");stage=active_stage();factory=PlanningWorldFactory(stage,task,cfg);rows=factory._table_boxes();world=CumotionWorldInterface(world_to_robot_base=factory.world_to_robot_base(),visualize_debug_prims=True)
paths=[r[0] for r in rows];n=len(rows);world.add_cubes(prim_paths=paths,sizes=wp.array(np.ones((n,1),np.float32),dtype=wp.float32),scales=wp.array(np.asarray([r[2] for r in rows],np.float32),dtype=wp.float32),safety_tolerances=wp.array(np.full((n,1),cfg["obstacle_safety_margin_m"],np.float32),dtype=wp.float32),poses=(wp.array(np.asarray([r[1] for r in rows],np.float32),dtype=wp.float32),wp.array(np.tile([[1,0,0,0]],(n,1)),dtype=wp.float32)),enabled_array=wp.array(np.ones(n,dtype=bool),dtype=bool))
out=[]
for i,row in enumerate(rows):
 prim=stage.GetPrimAtPath(f"/CumotionDebug/planner/table/{i}/Part0");lo,hi=(np.asarray(v,float) for v in bounds_min_max(prim));out.append({"index":i,"intended_min":(row[1]-row[2]/2).tolist(),"intended_max":(row[1]+row[2]/2).tolist(),"debug_min":lo.tolist(),"debug_max":hi.tolist()})
path=P/".runtime/cumotion_table_debug_bounds.json";path.write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),"boxes":out}
