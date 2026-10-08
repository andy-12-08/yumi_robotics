import json,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
from cumotion_pipeline.world import PlanningWorldFactory
P=HERE.parent;cfg=json.loads((P/"config/right_cumotion_pipeline.json").read_text());task=load_config(P/"config/bimanual_pick_place.json")
factory=PlanningWorldFactory(active_stage(),task,cfg);rows=[{"path":p,"center_m":c.tolist(),"size_m":s.tolist(),"minimum_m":(c-s/2).tolist(),"maximum_m":(c+s/2).tolist()} for p,c,s in factory._table_boxes()]
out={"boxes":rows};path=P/".runtime/table_planning_boxes.json";path.write_text(json.dumps(out,indent=2));CONNECTOR_RESULT={"accepted":True,"output":str(path),**out}
