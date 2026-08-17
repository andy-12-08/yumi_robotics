"""Host-side client for the Isaac Sim JSON file bridge."""

import argparse
import json
import os
import time
import uuid
from pathlib import Path


def send(project_root: Path, action: str, script: Path = None, timeout_s: float = 15.0):
    command_path = project_root / "isaac_yumi_bridge_command.json"
    response_path = project_root / "isaac_yumi_bridge_response.json"
    command_id = f"host-{int(time.time() * 1000)}-{uuid.uuid4().hex[:8]}"
    payload = {"id": command_id, "action": action}
    if script is not None:
        payload["path"] = str(script.resolve())
    temporary = command_path.with_name(f"{command_path.name}.{command_id}.tmp")
    temporary.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    replace_deadline = time.time() + min(3.0, timeout_s)
    while True:
        try:
            os.replace(str(temporary), str(command_path))
            break
        except PermissionError:
            if time.time() >= replace_deadline:
                raise
            time.sleep(0.05)
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if response_path.exists():
            try:
                response = json.loads(response_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                time.sleep(0.1)
                continue
            if response.get("id") == command_id:
                return response
        time.sleep(0.1)
    raise TimeoutError("Isaac bridge did not respond; load isaac_yumi_bridge.py in the Script Editor first")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("status", "brief", "run_file"))
    parser.add_argument("--project-root", type=Path, required=True)
    parser.add_argument("--script", type=Path)
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args()
    response = send(args.project_root, args.action, args.script, args.timeout)
    print(json.dumps(response, indent=2))
    raise SystemExit(0 if response.get("ok") else 1)


if __name__ == "__main__":
    main()
