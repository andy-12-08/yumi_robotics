"""Submit a robot_manipulation script to the already-running Isaac connector."""

from pathlib import Path
import argparse
import sys
import time


PROJECT = Path(__file__).resolve().parents[1]
REPOSITORY = PROJECT.parents[1]
CONNECTOR_PROJECT = REPOSITORY / "initial_yumi/pick_place_single_arm"
CONNECTOR_SCRIPTS = CONNECTOR_PROJECT / "scripts"
if str(CONNECTOR_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(CONNECTOR_SCRIPTS))

from connector.client import format_response, send
from connector.models import ConnectorRequest


parser = argparse.ArgumentParser()
parser.add_argument("script", nargs="?", default="run_left_cumotion_pick_place.py")
arguments = parser.parse_args()
target = (PROJECT / "scripts" / arguments.script).resolve()
if not target.is_relative_to((PROJECT / "scripts").resolve()):
    raise ValueError("script must stay inside robot_manipulation/scripts")
if target.name in {
    "run_bimanual_pick_place.py",
    "run_left_cumotion_pick_place.py",
    "run_right_cumotion_pick_place.py",
}:
    reload_target = (PROJECT / "scripts/reload_modified_stage.py").resolve()
    reload_response = send(ConnectorRequest(
        project_root=CONNECTOR_PROJECT,
        action="run_file",
        script=reload_target,
        timeout_s=120.0,
    ))
    if not reload_response.get("ok", False):
        print(format_response(reload_response, "run_file", reload_target, verbose=True))
        raise SystemExit(1)
    time.sleep(1.0)

response = send(ConnectorRequest(
    project_root=CONNECTOR_PROJECT,
    action="run_file",
    script=target,
    timeout_s=120.0,
))
print(format_response(response, "run_file", target, verbose=True))
