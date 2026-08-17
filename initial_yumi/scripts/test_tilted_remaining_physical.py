"""Physical validation of smallest feasible tilts for cases 2, 3 and 5."""
import json,os,time
from pathlib import Path
from ideal_robotic_system.bridge_client import send
from ideal_robotic_system.validate_consecutive import wait_for_result
ROOT=Path(__file__).resolve().parents[1]; SEARCH=ROOT/"tilted_remaining_failures_search.json"
CONFIG=ROOT/"tilted_failure_candidate.json"; OVERRIDE=ROOT/"ideal_robotic_system_experiment_config.json"
RESULT=ROOT/"final_autonomous_pick_place_result.json"; READY=ROOT/"final_autonomous_pick_place_ready.json"
REPORT=ROOT/"tilted_remaining_physical_validation.json"; STOP=ROOT/"scripts/ideal_robotic_system/stop_timeline.py"
START=ROOT/"scripts/ideal_robotic_system/start_timeline.py"; LOADER=ROOT/"scripts/run_configured_tilt_experiment.py"
def atomic(path,value):
 t=path.with_suffix(path.suffix+".tmp");t.write_text(json.dumps(value,indent=2),encoding="utf-8");os.replace(t,path)
def main():
 search=json.loads(SEARCH.read_text(encoding="utf-8"));outcomes=[]
 try:
  for label in ("02_outside_far_left","03_outside_top","05_outside_upper_left"):
   case=search["cases"][label]; best=case["best"]; xy=case["xy_m"]
   for trial in (1,2,3):
    atomic(CONFIG,{"label":label,"xy_m":xy,**best});atomic(OVERRIDE,{"forced_initial_cube_xy":xy})
    send(ROOT,"run_file",STOP,timeout_s=10);time.sleep(.3);loaded=send(ROOT,"run_file",LOADER,timeout_s=30)
    if not loaded.get("ok"):raise RuntimeError(loaded)
    ready=json.loads(READY.read_text(encoding="utf-8"));send(ROOT,"run_file",START,timeout_s=10)
    result=wait_for_result(RESULT,ready["run_id"],150);send(ROOT,"run_file",STOP,timeout_s=10)
    item={"label":label,"xy_m":xy,"angle_deg":best["angle_deg"],"azimuth_deg":best["azimuth_deg"],"trial":trial,"passed":bool(result.get("passed")),"attempts_used":result.get("attempts_used"),"failure_reason":result.get("failure_reason"),"final_place_xy_error_m":result.get("final_place_xy_error_m")}
    outcomes.append(item);atomic(REPORT,{"complete":False,"outcomes":outcomes});print(f"{label} trial={trial} passed={item['passed']} reason={item['failure_reason']}",flush=True)
    if not item["passed"]:break
  summary={label:{"runs":len([x for x in outcomes if x["label"]==label]),"passes":sum(x["passed"] for x in outcomes if x["label"]==label)} for label in ("02_outside_far_left","03_outside_top","05_outside_upper_left")}
  atomic(REPORT,{"complete":True,"summary":summary,"outcomes":outcomes})
 finally:
  for p in (CONFIG,OVERRIDE):
   if p.exists():p.unlink()
  try:send(ROOT,"run_file",STOP,timeout_s=10)
  except Exception:pass
if __name__=="__main__":main()
