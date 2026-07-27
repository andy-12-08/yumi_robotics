"""
Minimal Isaac file bridge for YuMi experiments.

Run inside Isaac:
exec(open("scripts/isaac_yumi_bridge.py", "r", encoding="utf-8").read())

This bridge intentionally avoids HTTP servers. It polls a JSON command file
from Isaac's main update loop and can run project-local scripts on request.
"""

import json
import os
import time
import builtins
import threading
from pathlib import Path

import carb
import omni.kit.app
import omni.usd


BRIDGE_VERSION = "simple-file-bridge-v1"


def resolve_project_root():
    candidates = []
    if "__file__" in globals():
        candidates.append(Path(__file__).resolve().parents[1])
    cwd = Path.cwd()
    candidates.extend([cwd, cwd.parent])
    for candidate in candidates:
        if (candidate / "yumi" / "yumi_description" / "urdf" / "yumi.urdf").exists():
            return candidate
    return candidates[0]


PROJECT_ROOT = resolve_project_root()

STATUS_PATH = Path(
    os.environ.get(
        "ISAAC_BRIDGE_STATUS_PATH",
        str(PROJECT_ROOT / "isaac_yumi_bridge_status.json"),
    )
)
COMMAND_PATH = Path(
    os.environ.get(
        "ISAAC_BRIDGE_COMMAND_PATH",
        str(PROJECT_ROOT / "isaac_yumi_bridge_command.json"),
    )
)
RESPONSE_PATH = Path(
    os.environ.get(
        "ISAAC_BRIDGE_RESPONSE_PATH",
        str(PROJECT_ROOT / "isaac_yumi_bridge_response.json"),
    )
)

_SUBSCRIPTION = None
_LAST_COMMAND_ID = None
_LAST_STATUS_TIME = 0.0
_STATE_NAME = "_yumi_simple_file_bridge_state"


def _state():
    state = getattr(builtins, _STATE_NAME, None)
    if not isinstance(state, dict):
        state = {
            "subscriptions": [],
            "last_command_id": None,
            "last_status_time": 0.0,
            "worker": None,
            "worker_stop": False,
            "busy": False,
        }
        setattr(builtins, _STATE_NAME, state)
    state.setdefault("subscriptions", [])
    state.setdefault("worker", None)
    state.setdefault("worker_stop", False)
    state.setdefault("busy", False)
    return state


def _read_command_id():
    if not COMMAND_PATH.exists():
        return None
    try:
        payload = json.loads(COMMAND_PATH.read_text())
    except Exception:
        return None
    return payload.get("id")


def _read_command_payload():
    if not COMMAND_PATH.exists():
        return None
    try:
        return json.loads(COMMAND_PATH.read_text())
    except Exception:
        return None


def _write_json(path, payload):
    path.write_text(json.dumps(payload, indent=2, default=str), encoding="utf-8")


def _write_status(extra=None):
    state = _state()
    payload = {
        "ok": True,
        "version": BRIDGE_VERSION,
        "mode": "file_poll_on_update",
        "command_path": str(COMMAND_PATH),
        "response_path": str(RESPONSE_PATH),
        "last_command_id": state.get("last_command_id"),
        "time": time.time(),
    }
    if extra:
        payload.update(extra)
    try:
        _write_json(STATUS_PATH, payload)
    except Exception as exc:
        carb.log_warn(f"YuMi bridge could not write status: {exc}")
    return payload


def _stage_brief():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return {"stage": None, "prim_count": 0, "interesting": []}
    interesting = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        name = path.lower()
        if any(key in name for key in ("yumi", "cube", "finger", "ground")):
            interesting.append({"path": path, "type": prim.GetTypeName()})
        if len(interesting) >= 80:
            break
    return {
        "stage": str(stage.GetRootLayer().identifier),
        "prim_count": sum(1 for _ in stage.Traverse()),
        "interesting": interesting,
    }


def _is_allowed_script(path):
    try:
        resolved = Path(path).resolve()
    except Exception:
        return False
    if resolved.suffix != ".py":
        return False

    resolved_text = os.path.normcase(os.path.abspath(str(resolved))).replace("/", "\\")
    project_text = os.path.normcase(os.path.abspath(str(PROJECT_ROOT))).replace("/", "\\")
    if resolved_text == project_text or resolved_text.startswith(project_text.rstrip("\\") + "\\"):
        return True

    try:
        resolved.relative_to(PROJECT_ROOT)
    except ValueError:
        return False
    return True


def _run_file(path):
    started = time.time()
    if not _is_allowed_script(path):
        return {"ok": False, "elapsed_s": 0.0, "error": "script path is outside project or is not a .py file", "path": path}
    with open(path, "r", encoding="utf-8") as f:
        code = compile(f.read(), path, "exec")
    namespace = {"__file__": path, "__name__": "__isaac_bridge_exec__"}
    exec(code, namespace, namespace)
    return {"ok": True, "elapsed_s": round(time.time() - started, 3)}


def _execute_command(payload):
    started = time.time()
    action = payload.get("action")
    if action == "brief":
        return {"ok": True, "elapsed_s": round(time.time() - started, 3), "brief": _stage_brief()}
    if action == "status":
        return {"ok": True, "elapsed_s": round(time.time() - started, 3), "brief": _stage_brief()}
    if action == "run_file":
        path = payload.get("path")
        if not path or not os.path.exists(path):
            return {"ok": False, "elapsed_s": round(time.time() - started, 3), "error": "path missing", "path": path}
        try:
            result = _run_file(path)
        except SystemExit as exc:
            if exc.code not in (None, 0):
                raise
            result = {"ok": True, "elapsed_s": round(time.time() - started, 3)}
        return {
            "ok": bool(result.get("ok")),
            "elapsed_s": round(time.time() - started, 3),
            "task": {"path": path, "done": True, "result": result},
            "brief": _stage_brief(),
        }
    return {"ok": False, "elapsed_s": round(time.time() - started, 3), "error": f"unknown action {action!r}"}


def _poll_command_file():
    state = _state()
    if state.get("busy"):
        return
    if not COMMAND_PATH.exists():
        return
    try:
        payload = json.loads(COMMAND_PATH.read_text())
    except PermissionError:
        # Windows can briefly lock the command file while Codex replaces it.
        # Treat that as "no complete command yet" so the bridge keeps ticking.
        return
    except Exception:
        # The command file can be observed mid-write from WSL/Windows. Ignore
        # partial JSON and poll again on the next tick rather than poisoning the
        # response or stopping progress.
        return

    command_id = payload.get("id")
    if command_id is None or command_id == state.get("last_command_id"):
        return

    state["last_command_id"] = command_id
    state["busy"] = True
    _write_status({"command_started": command_id, "busy": True})
    try:
        result = _execute_command(payload)
    except BaseException as exc:
        carb.log_error(f"YuMi bridge command failed: {exc}")
        result = {"ok": False, "error": repr(exc)}
    finally:
        state["busy"] = False
    result["id"] = command_id
    result["time"] = time.time()
    _write_json(RESPONSE_PATH, result)
    _write_status({"last_result_ok": result.get("ok")})


def _on_update(_event):
    state = _state()
    _poll_command_file()
    now = time.time()
    if now - float(state.get("last_status_time") or 0.0) >= 2.0:
        state["last_status_time"] = now
        _write_status({"heartbeat": True})


def _worker_loop():
    state = _state()
    carb.log_info("YuMi bridge heartbeat worker thread started.")
    while not state.get("worker_stop"):
        try:
            now = time.time()
            if now - float(state.get("last_status_time") or 0.0) >= 2.0:
                state["last_status_time"] = now
                _write_status({"heartbeat": True, "worker_alive": True, "busy": bool(state.get("busy"))})
        except BaseException as exc:
            try:
                _write_json(RESPONSE_PATH, {"ok": False, "error": repr(exc), "time": time.time()})
            except Exception:
                pass
            carb.log_error(f"YuMi bridge worker error: {exc}")
        time.sleep(1.0)
    carb.log_info("YuMi bridge heartbeat worker thread stopped.")


def _ensure_worker():
    state = _state()
    worker = state.get("worker")
    if worker is not None and worker.is_alive():
        return worker
    state["worker_stop"] = False
    worker = threading.Thread(target=_worker_loop, name="yumi_file_bridge_worker", daemon=True)
    state["worker"] = worker
    worker.start()
    return worker


def start_bridge():
    state = _state()
    state["worker_stop"] = True
    worker = state.get("worker")
    if worker is not None and worker.is_alive():
        worker.join(timeout=1.5)
    for subscription in list(state.get("subscriptions") or []):
        try:
            subscription.unsubscribe()
        except Exception:
            pass
    state["subscriptions"] = []
    state["busy"] = False
    # Critical safety behavior: never execute an existing command during bridge
    # reload. Running a project script from Script Editor startup can block the
    # Isaac UI; commands should be sent only after this bridge is ready.
    existing = _read_command_payload()
    state["last_command_id"] = _read_command_id()
    stream = omni.kit.app.get_app().get_update_event_stream()
    subscription = stream.create_subscription_to_pop(_on_update, name=f"yumi_simple_file_bridge_{int(time.time() * 1000)}")
    state["subscriptions"].append(subscription)
    _ensure_worker()
    payload = _write_status({"started": True, "skipped_existing_command_id": state.get("last_command_id")})
    carb.log_info(f"YuMi simple file bridge started: {payload}")
    return payload


start_bridge()
