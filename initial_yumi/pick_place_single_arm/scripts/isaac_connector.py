"""
Minimal Isaac file connector for YuMi experiments.

Run this file directly in Isaac Sim, or set ``YUMI_PICK_PLACE_ROOT`` when the
Script Editor cannot preserve this file's ``__file__`` location.

This connector intentionally avoids HTTP servers. It polls a JSON command file
from Isaac's main update loop and can run project-local scripts on request.
"""

import json
import os
import sys
import time
import builtins
import importlib
import threading
import traceback
from pathlib import Path

import carb
import omni.kit.app
import omni.usd

_root_override = os.environ.get("YUMI_PICK_PLACE_ROOT")
if _root_override:
    # Embedded Script Editor execution may replace __file__ and isolate
    # sys.path. Treat the explicit root as the startup boundary and validate
    # it using only the standard library before importing project modules.
    PROJECT_ROOT = Path(_root_override).expanduser().resolve()
    if not (PROJECT_ROOT / "config" / "yumi_pick_place_config.json").is_file() or not (
        PROJECT_ROOT / "scripts"
    ).is_dir():
        raise RuntimeError(
            "YUMI_PICK_PLACE_ROOT is invalid: "
            f"{PROJECT_ROOT}. Expected config/yumi_pick_place_config.json and scripts/."
        )
    _project_scripts = str((PROJECT_ROOT / "scripts").resolve())
    if _project_scripts not in sys.path:
        sys.path.insert(0, _project_scripts)
else:
    _script_candidates = []
    if "__file__" in globals():
        _script_candidates.append(Path(__file__).resolve().parent)
    _script_candidates.extend((Path.cwd() / "scripts", Path.cwd()))
    for _candidate in _script_candidates:
        if (_candidate / "project_paths.py").is_file():
            sys.path.insert(0, str(_candidate.resolve()))
            break
    try:
        discover_project_root = importlib.import_module("project_paths").discover_project_root
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "Cannot locate project_paths.py. Run isaac_connector.py as a "
            "file, change Isaac's working directory to the application root, "
            "or set YUMI_PICK_PLACE_ROOT to the pick_place_single_arm folder."
        ) from exc
    PROJECT_ROOT = discover_project_root(globals().get("__file__"))

_atomic_json = importlib.import_module("atomic_json")
_atomic_json = importlib.reload(_atomic_json)
write_json_atomic = _atomic_json.write_json_atomic
from controller_lifecycle import release_controller


CONNECTOR_VERSION = "simple-file-connector-v1"


def _release_camera(camera):
    """Release one camera and its render-product resources defensively.

    Args:
        camera: Camera-like object exposing optional pause and destroy methods.

    Returns:
        Whether a non-null camera was processed.
    """
    if camera is None:
        return False
    try:
        if hasattr(camera, "pause"):
            camera.pause()
        camera.destroy()
    except Exception:
        pass
    return True


def _release_known_application_resources(runtime):
    """Release controllers, tasks, and cameras before application-module reload.

    Args:
        runtime: Connector state dictionary containing application resources.

    Returns:
        Diagnostic counts describing the resources released or cancelled.
    """
    released_controllers = 0
    seen = set()
    controllers = getattr(runtime, "controllers", None)
    if isinstance(controllers, dict):
        for controller in tuple(controllers.values()):
            identity = id(controller)
            if identity not in seen and release_controller(controller):
                seen.add(identity)
                released_controllers += 1
        controllers.clear()

    cameras = []
    if runtime is not None:
        cameras.append(getattr(runtime, "shared_camera", None))
    released_cameras = sum(
        1 for camera in {id(camera): camera for camera in cameras if camera is not None}.values()
        if _release_camera(camera)
    )

    if runtime is not None:
        for attribute in (
            "shared_camera",
            "shared_camera_key",
            "shared_camera_stage",
            "shared_camera_pose",
        ):
            try:
                setattr(runtime, attribute, None)
            except Exception:
                pass
    return {
        "released_controllers": released_controllers,
        "released_cameras": released_cameras,
    }


def _clear_application_module_cache():
    """Make a connector reload a deterministic application reload.

    Isaac Sim owns a long-lived Python process.  Modules imported by an older
    connector otherwise retain old configuration values and paths after files are
    moved or renamed on disk.
    """
    runtime = getattr(builtins, "_yumi_runtime_state", None)
    active_task = getattr(runtime, "control_task", None)
    if active_task is not None and not active_task.done():
        raise RuntimeError(
            "Cannot reload the connector while a control cycle is running"
        )
    _release_known_application_resources(runtime)
    # RuntimeState is a validated schema, so a source-level field rename must
    # replace the persistent model rather than reuse an instance of the old
    # class held by Isaac's long-lived interpreter.
    setattr(builtins, "_yumi_runtime_state", None)
    roots = ("manipulation", "pick_place")
    exact = {"project_paths"}
    removed = []
    for name in tuple(sys.modules):
        if name in exact or any(
            name == root or name.startswith(f"{root}.") for root in roots
        ):
            sys.modules.pop(name, None)
            removed.append(name)
    importlib.invalidate_caches()
    return sorted(removed)


def _purge_application_bytecode():
    """Remove application bytecode that could mask rapid source edits.

    Returns:
        Paths of bytecode files removed from the reloadable application tree.
    """
    removed = []
    scripts_root = (PROJECT_ROOT / "scripts").resolve()
    for cache_dir in scripts_root.rglob("__pycache__"):
        for bytecode in cache_dir.glob("*.pyc"):
            try:
                bytecode.unlink()
                removed.append(str(bytecode))
            except OSError:
                pass
    importlib.invalidate_caches()
    return removed


def _configure_unattended_updates():
    """Keep Kit simulation updates active while its GUI is unfocused.

    Side Effects:
        Best-effort changes supported Kit background-throttling settings and
        leaves unavailable settings untouched.
    """
    settings = carb.settings.get_settings()
    values = {
        "/app/renderer/skipWhileMinimized": False,
        "/app/renderer/sleepMsOnFocus": 0,
        "/app/renderer/sleepMsOutOfFocus": 0,
        "/rtx/ecoMode/enabled": False,
    }
    for path, value in values.items():
        settings.set(path, value)
    return values


CONNECTOR_DIR = PROJECT_ROOT / ".runtime" / "connector"
CONNECTOR_DIR.mkdir(parents=True, exist_ok=True)

STATUS_PATH = Path(
    os.environ.get(
        "ISAAC_CONNECTOR_STATUS_PATH",
        str(CONNECTOR_DIR / "isaac_connector_status.json"),
    )
)
COMMAND_PATH = Path(
    os.environ.get(
        "ISAAC_CONNECTOR_COMMAND_PATH",
        str(CONNECTOR_DIR / "isaac_connector_command.json"),
    )
)
RESPONSE_PATH = Path(
    os.environ.get(
        "ISAAC_CONNECTOR_RESPONSE_PATH",
        str(CONNECTOR_DIR / "isaac_connector_response.json"),
    )
)

_STATE_NAME = "_yumi_simple_file_connector_state"


def _state():
    """Return process-persistent connector state stored in ``builtins``.

    The Isaac Script Editor can execute this module repeatedly in one Python
    process. Storing state in ``builtins`` lets a reload stop old workers and
    subscriptions instead of leaving duplicate connector instances active.

    Returns:
        Mutable connector state with initialized lifecycle fields.
    """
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
    """Read the current command identifier without executing the command.

    Returns:
        Command identifier when a complete command exists; otherwise ``None``.
    """
    if not COMMAND_PATH.exists():
        return None
    try:
        payload = json.loads(COMMAND_PATH.read_text())
    except Exception:
        return None
    return payload.get("id")


def _write_json(path, payload):
    """Atomically publish connector state despite transient Windows locks.

    Args:
        path: Destination JSON path.
        payload: JSON-serializable state or response mapping.
    """
    write_json_atomic(
        path,
        payload,
        replace_timeout_s=0.9,
        retry_interval_s=0.025,
    )


def _write_status(extra=None):
    """Publish connector health and optionally merge operation-specific fields.

    Args:
        extra: Optional status fields that override the base heartbeat payload.

    Returns:
        The complete status payload, even when publication fails.
    """
    state = _state()
    payload = {
        "ok": True,
        "version": CONNECTOR_VERSION,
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
        carb.log_warn(f"YuMi connector could not write status: {exc}")
    return payload


def _stage_brief():
    """Summarize the open USD stage for connector diagnostics.

    Returns:
        Stage identifier, total prim count, and up to 80 relevant YuMi,
        cube, finger, or ground prim descriptions.
    """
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
    """Check whether a command may execute a project-owned Python script.

    Args:
        path: Candidate script path supplied by the connector client.

    Returns:
        ``True`` only for an existing ``.py`` file inside the project root.
    """
    try:
        resolved = Path(path).expanduser().resolve()
        project_root = PROJECT_ROOT.resolve()
        repository_root = project_root.parents[1]
        bimanual_root = (
            repository_root / "modified_yumi" / "robot_manipulation" / "scripts"
        ).resolve()
    except (OSError, RuntimeError, TypeError, ValueError):
        return False
    return (
        resolved.is_file()
        and resolved.suffix.lower() == ".py"
        and (
            resolved.is_relative_to(project_root)
            or resolved.is_relative_to(bimanual_root)
        )
    )


def _run_file(path, arguments=None):
    """Execute an authorized project script inside Isaac's interpreter.

    Args:
        path: Candidate Python script path within the project scripts directory.
        arguments: Optional validated argument mapping exposed to the script.

    Returns:
        Normalized script result and execution metadata.
    """
    started = time.time()
    if not _is_allowed_script(path):
        return {"ok": False, "elapsed_s": 0.0, "error": "script path is outside project or is not a .py file", "path": path}
    if Path(path).name == "run_pick_place.py":
        _clear_application_module_cache()
        _purge_application_bytecode()
    with open(path, "r", encoding="utf-8") as f:
        code = compile(f.read(), path, "exec")
    namespace = {
        "__file__": path,
        "__name__": "__isaac_connector_exec__",
        "CONNECTOR_ARGUMENTS": dict(arguments or {}),
    }
    exec(code, namespace, namespace)
    connector_result = namespace.get("CONNECTOR_RESULT")
    accepted = not isinstance(connector_result, dict) or connector_result.get("accepted", True)
    return {
        "ok": bool(accepted),
        "elapsed_s": round(time.time() - started, 3),
        "submission": connector_result,
    }


def _execute_command(payload):
    """Dispatch one validated connector command on Isaac's update thread.

    Args:
        payload: Command dictionary containing an action and action arguments.

    Returns:
        JSON-compatible command result with success and elapsed-time fields.
    """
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
            result = _run_file(path, payload.get("arguments"))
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
    """Execute one new command and publish its response atomically.

    Duplicate command identifiers and partially written files are ignored.
    The connector retains a completed response if Windows temporarily prevents
    replacement, ensuring a non-idempotent command is not executed twice.
    """
    state = _state()
    if state.get("busy"):
        return
    if not COMMAND_PATH.exists():
        return
    try:
        payload = json.loads(COMMAND_PATH.read_text())
    except PermissionError:
        # Windows can briefly lock the command file while Codex replaces it.
        # Treat that as "no complete command yet" so the connector keeps ticking.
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
        detail = traceback.format_exc()
        carb.log_error(f"YuMi connector command failed: {detail}")
        result = {
            "ok": False,
            "error": repr(exc),
            "exception_type": type(exc).__name__,
            "traceback": detail,
        }
    finally:
        state["busy"] = False
    result["id"] = command_id
    result["time"] = time.time()
    try:
        _write_json(RESPONSE_PATH, result)
        state["pending_response"] = None
    except BaseException as exc:
        # Preserve the completed result for a later update instead of killing
        # the callback or re-executing a non-idempotent command.
        state["pending_response"] = result
        carb.log_error(f"YuMi connector response write deferred: {exc}")
    _write_status({"last_result_ok": result.get("ok")})


def _on_update(_event):
    """Service connector commands during an Isaac application update.

    Args:
        _event: Kit update event; its contents are not required.

    Side Effects:
        Polls commands, retries deferred responses, and writes heartbeats.
        All errors are contained so the Kit subscription remains active.
    """
    state = _state()
    now = time.time()
    state["last_update_callback_time"] = now
    try:
        pending = state.get("pending_response")
        if pending is not None:
            _write_json(RESPONSE_PATH, pending)
            state["pending_response"] = None
        _poll_command_file()
        if now - float(state.get("last_status_time") or 0.0) >= 2.0:
            state["last_status_time"] = now
            _write_status({"heartbeat": True, "update_callback_alive": True})
        state["last_update_error"] = None
    except BaseException as exc:
        # Never let a transient filesystem or command error unregister Kit's
        # update callback.  The next application update will retry.
        state["last_update_error"] = repr(exc)
        carb.log_error(f"YuMi connector update callback recovered from: {exc}")


def _worker_loop():
    """Publish health heartbeats independently of Isaac's update callback.

    The daemon reports whether the main update loop is responsive and remains
    alive until the process-persistent ``worker_stop`` flag is set.
    """
    state = _state()
    carb.log_info("YuMi connector heartbeat worker thread started.")
    while not state.get("worker_stop"):
        try:
            now = time.time()
            if now - float(state.get("last_status_time") or 0.0) >= 2.0:
                state["last_status_time"] = now
                callback_time = float(state.get("last_update_callback_time") or 0.0)
                callback_age = None if callback_time <= 0.0 else round(now - callback_time, 3)
                main_loop_healthy = callback_age is None or callback_age <= 10.0
                _write_status({
                    "ok": main_loop_healthy,
                    "heartbeat": True,
                    "worker_alive": True,
                    "busy": bool(state.get("busy")),
                    "main_loop_healthy": main_loop_healthy,
                    "update_callback_age_s": callback_age,
                    "last_update_error": state.get("last_update_error"),
                })
        except BaseException as exc:
            try:
                _write_json(RESPONSE_PATH, {"ok": False, "error": repr(exc), "time": time.time()})
            except Exception:
                pass
            carb.log_error(f"YuMi connector worker error: {exc}")
        time.sleep(1.0)
    carb.log_info("YuMi connector heartbeat worker thread stopped.")


def _ensure_worker():
    """Return the active heartbeat worker, creating it when necessary.

    Returns:
        A live daemon thread that runs the connector heartbeat loop.
    """
    state = _state()
    worker = state.get("worker")
    if worker is not None and worker.is_alive():
        return worker
    state["worker_stop"] = False
    worker = threading.Thread(target=_worker_loop, name="yumi_file_connector_worker", daemon=True)
    state["worker"] = worker
    worker.start()
    return worker


def start_connector():
    """Start or safely reload the file-based Isaac command connector.

    Existing workers and Kit subscriptions are stopped before replacements
    are registered. Any command already present is marked as observed so a
    reload cannot unexpectedly repeat a robot action.

    Returns:
        The initial connector status payload written after startup.
    """
    state = _state()
    cleared_modules = _clear_application_module_cache()
    purged_bytecode = _purge_application_bytecode()
    unattended_settings = _configure_unattended_updates()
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
    # Critical safety behavior: never execute an existing command during connector
    # reload. Running a project script from Script Editor startup can block the
    # Isaac UI; commands should be sent only after this connector is ready.
    state["last_command_id"] = _read_command_id()
    stream = omni.kit.app.get_app().get_update_event_stream()
    subscription = stream.create_subscription_to_pop(_on_update, name=f"yumi_simple_file_connector_{int(time.time() * 1000)}")
    state["subscriptions"].append(subscription)
    _ensure_worker()
    payload = _write_status({
        "started": True,
        "cleared_application_modules": cleared_modules,
        "purged_bytecode_count": len(purged_bytecode),
        "skipped_existing_command_id": state.get("last_command_id"),
        "unattended_settings": unattended_settings,
    })
    carb.log_info(f"YuMi simple file connector started: {payload}")
    return payload


start_connector()
