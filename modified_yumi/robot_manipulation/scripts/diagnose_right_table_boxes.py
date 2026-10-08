"""Identify the conservative table proxy piece blocking right-arm approach."""
import json
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.assets import RobotAssetFactory
from cumotion_pipeline.backend import CumotionBackend, joint_length
from cumotion_pipeline.world import PlanningWorldFactory

PROJECT=HERE.parent; REPOSITORY=PROJECT.parents[1]
base=json.loads((PROJECT/"config/right_cumotion_pipeline.json").read_text()); base["max_graph_iterations"]=8000
task=load_config(PROJECT/"config/bimanual_pick_place.json")
start=np.radians(json.loads((PROJECT/".runtime/right_home_exit_candidates.json").read_text())["candidates"][0]["pose_deg"])
tested=json.loads((PROJECT/".runtime/right_aligned_approach_search.json").read_text())["tested"]
usable=[r for r in tested if r.get("reason")=="no_home_side_bridge"]
representatives=[usable[0],usable[len(usable)//2],usable[-1]]

class SelectedTable(PlanningWorldFactory):
    def __init__(self,*args,selected=None,**kwargs): super().__init__(*args,**kwargs); self.selected=selected
    def obstacle_boxes(self):
        rows=self._table_boxes()
        return rows if self.selected is None else [rows[self.selected]]

output=PROJECT/".runtime/right_table_box_diagnosis.json"
progress=json.loads(output.read_text()) if output.exists() else {"next_index":0,"results":{}}
selections=[0,1,2,3,4,None]; index=int(progress["next_index"])
if index<len(selections):
    selected=selections[index]; cfg=dict(base); cfg["include_obstacle_groups"]=["table"]
    backend=CumotionBackend(RobotAssetFactory(REPOSITORY,PROJECT/".runtime",cfg).build("empty"),SelectedTable(active_stage(),task,cfg,selected=selected),cfg)
    costs=[]
    for row in representatives:
        path=backend.graph.plan_to_cspace_target(start,np.radians(row["pose_deg"]))
        costs.append(None if path is None else joint_length(np.asarray(path.get_waypoints().numpy(),float)))
    progress["results"]["all" if selected is None else str(selected)]=costs
    progress["next_index"]=index+1
progress["total"]=len(selections)
output.write_text(json.dumps(progress,indent=2))
CONNECTOR_RESULT={"accepted":True,"output":str(output),"complete":progress["next_index"]==len(selections),**progress}
